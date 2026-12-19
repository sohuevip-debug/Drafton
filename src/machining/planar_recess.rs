//! Strict rectangular recess reconstruction on the original native AAG.
//! No virtual edge is accepted as a real rim. This is geometric evidence,
//! not proof of a particular machining process or tool accessibility.
use std::collections::{BTreeMap,BTreeSet};
use cad_ir::topology::{BRepTopology,CurveGeometry,TopologyId,WireRole};
use crate::topology::brep_aag::{BrepAag,AnalyticSurface,DihedralSource,EdgeTopology};
use crate::topology::EdgeAdjacencyKind;
use crate::machining::evidence::SupportingEvidenceRecord;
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
pub(super) fn parallel(a:[f64;3],b:[f64;3])->bool{
    let (Some(a),Some(b))=(unit(a),unit(b))else{return false;};
    norm(cross(a,b))<=1e-6
}
pub(super) fn near(a:f64,b:f64,t:f64)->bool{a.is_finite()&&b.is_finite()&&(a-b).abs()<=t}
pub(super) fn plane(g:&BrepAag,id:TopologyId)->Option<Plane>{
    match g.nodes().get(&id)?.analytic?{AnalyticSurface::Plane{origin,normal}=>Some(Plane{origin,normal}),_=>None}
}
pub(super) fn clean(g:&BrepAag,id:TopologyId,anchor:TopologyId)->bool{
    let (Some(n),Some(a))=(g.nodes().get(&id),g.nodes().get(&anchor))else{return false;};
    n.closed_solid&&n.solids.len()==1&&n.shells.len()==1&&n.solids==a.solids&&n.shells==a.shells&&
        n.tolerance.is_finite()&&n.tolerance>=0.0&&!g.has_ambiguous_boundary(id)&&!g.face_edges(id).is_empty()&&
        g.face_edges(id).iter().all(|e|g.edges()[e].topology==EdgeTopology::Manifold)
}
pub(super) fn edge_points(b:&BRepTopology,g:&BrepAag,id:TopologyId,t:f64)->Option<[(TopologyId,[f64;3]);2]>{
    if !t.is_finite()||t<=0.0{return None;}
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
    if wanted.is_empty()||wanted.len()!=edges.len(){return false;}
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
    if !c.width.is_finite()||c.width<=0.0||!c.common_length.is_finite()||c.common_length<=0.0||
        c.walls[0]==c.walls[1]||c.walls.contains(&c.floor)||c.rims[0]==c.rims[1]{return None;}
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
        else if near(first.bounds[1][1],0.,t)&&first.bounds[1][0]< -100.*t{f.normal.map(|v|-v)}
        else{return None;};
    let depth=first.bounds[1][1]-first.bounds[1][0];
    if !depth.is_finite()||depth<=100.*t||t>=depth*0.005{return None;}
    let mut tops=Vec::new();let mut hosts=BTreeSet::new();
    // Build the expected external boundary from the actual opening
    // floor edges, wall-end edges and mouth rims, not their positions.
    let mut boundary=BTreeSet::new();
    for slot in 0..4{
        if openings[slot].is_some(){boundary.insert(rect.edges[slot]);}
    }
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
        if !boundary.insert(top){return None;}
        hosts.insert(host);tops.push((host,top));
        for end in 0..2{
            let adjacent_slot=2*(1-k)+end;
            if let Some(other)=walls[adjacent_slot]{
                if neighbour(g,wall,r.edges[end],Concave)!=Some(other){return None;}
            }else if let Some(other)=openings[adjacent_slot]{
                if neighbour(g,wall,r.edges[end],Convex)!=Some(other)||
                    !wire_contains(b,g,other,r.edges[end],WireRole::Outer)||!boundary.insert(r.edges[end]){return None;}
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
    let owned:BTreeSet<_>=std::iter::once(floor).chain(wall_ids.iter().copied()).collect();
    let mut actual=BTreeSet::new();
    for &face in &owned{
        for &edge in g.face_edges(face){
            let fs=g.edge_faces(edge);
            if fs.len()!=2||!fs.contains(&face){return None;}
            let Some(&other)=fs.iter().find(|&&id|id!=face)else{return None;};
            if !owned.contains(&other){
                if !hosts.contains(&other)||g.dihedrals().get(&edge)!=Some(&Convex){return None;}
                actual.insert(edge);
            }else if g.dihedrals().get(&edge)!=Some(&Concave){return None;}
        }
    }
    if actual!=boundary{return None;}
    let mut wall_ids=wall_ids;wall_ids.sort_unstable();
    let mut floor_rims=rect.edges.to_vec();floor_rims.sort_unstable();
    let mut top_rims=top_rims;top_rims.sort_unstable();
    let (width,length)=if kind==Kind::Pocket{(width.min(length),width.max(length))}else{(width,length)};
    Some(Verified{kind,floor,walls:wall_ids,hosts:hosts.into_iter().collect(),opening_faces,
        floor_rims,top_rims,width,length,depth})
}

// Convex polygon pocket, independent of the opposing-wall seed. The cyclic
// floor loop is reconstructed from actual vertex IDs, never wire list order.
fn polygon(b:&BRepTopology,g:&BrepAag,floor:TopologyId,raised:bool)->Option<(Vec<TopologyId>,TopologyId,Vec<TopologyId>,Vec<TopologyId>,f64,f64,usize)>{
    polygon_outer(b,g,floor,raised,false)
}
fn polygon_outer(b:&BRepTopology,g:&BrepAag,floor:TopologyId,raised:bool,with_islands:bool)
    ->Option<(Vec<TopologyId>,TopologyId,Vec<TopologyId>,Vec<TopologyId>,f64,f64,usize)>{
    polygon_outer_impl(b,g,floor,raised,with_islands,false)
}
fn polygon_outer_impl(b:&BRepTopology,g:&BrepAag,floor:TopologyId,raised:bool,with_islands:bool,allow_rectangle:bool)
    ->Option<(Vec<TopologyId>,TopologyId,Vec<TopologyId>,Vec<TopologyId>,f64,f64,usize)>{
    use EdgeAdjacencyKind::{Concave,Convex};
    let cap_kind=if raised{Convex}else{Concave};
    let host_kind=if raised{Concave}else{Convex};
    let f=plane(g,floor)?;
    if !clean(g,floor,floor){return None;}
    let n=g.nodes().get(&floor)?;
    let face=g.face(b,floor)?;
    if !n.trim.has_one_closed_outer()||face.wires.len()!=face.wire_roles.len(){return None;}
    if with_islands{
        if raised||!(2..=9).contains(&face.wires.len())||
            face.wire_roles.iter().filter(|&&r|r==WireRole::Inner).count()+1!=face.wires.len(){return None;}
    }else if n.trim.inner!=0||face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{return None;}
    let outer=face.wire_roles.iter().position(|r|*r==WireRole::Outer)?;
    let wire=g.wire(b,face.wires[outer])?;
    let count=wire.edges.len();
    if !wire.is_closed||!(3..=64).contains(&count)||!source_wire_cycle(b,g,&wire.edges)||
        (!with_islands&&(g.face_edges(floor).len()!=count||
        wire.edges.iter().copied().collect::<BTreeSet<_>>()!=g.face_edges(floor).iter().copied().collect())){return None;}
    if wire.edges.iter().any(|&id|neighbour(g,floor,id,cap_kind).is_none()){return None;}
    let mut t=n.tolerance.max(1e-8);
    for &id in &wire.edges{
        let e=g.edge(b,id)?;
        if !e.tolerance.is_finite()||e.tolerance<0.{return None;}t=t.max(e.tolerance);
        for &v in &e.vertices{let x=g.vertex(b,v)?.tolerance;if !x.is_finite()||x<0.{return None;}t=t.max(x);}
    }
    t*=4.;
    if !t.is_finite(){return None;}
    let mut adjacent=BTreeMap::<TopologyId,Vec<(TopologyId,TopologyId)>>::new();
    let mut points=BTreeMap::new();
    for &id in &wire.edges{
        let [(a,p),(c,q)]=edge_points(b,g,id,t)?;
        if dot(sub(p,f.origin),f.normal).abs()>t||dot(sub(q,f.origin),f.normal).abs()>t{return None;}
        points.insert(a,p);points.insert(c,q);
        adjacent.entry(a).or_default().push((c,id));adjacent.entry(c).or_default().push((a,id));
    }
    if adjacent.len()!=count||adjacent.values().any(|v|v.len()!=2){return None;}
    let start=*adjacent.keys().next()?;
    let mut current=start;let mut previous=None;let mut used=BTreeSet::new();
    let mut verts=Vec::new();let mut rims=Vec::new();
    for _ in 0..count{
        if !used.insert(current){return None;}
        verts.push(points[&current]);
        let &(next,edge)=adjacent.get(&current)?.iter().find(|(v,_)|Some(*v)!=previous)?;
        rims.push(edge);previous=Some(current);current=next;
    }
    if current!=start{return None;}
    let dirs=(0..count).map(|i|unit(sub(verts[(i+1)%count],verts[i]))).collect::<Option<Vec<_>>>()?;
    // Signed winding classifies each real corner, including reflex
    // corners, independently of wire traversal and plane normal sign.
    let x=dirs[0];let y=cross(f.normal,x);
    let p:Vec<_>=verts.iter().map(|v|{let d=sub(*v,verts[0]);[dot(d,x),dot(d,y)]}).collect();
    if !crate::topology::aag_fold::simple_polygon(&p,t){return None;}
    let twice_area=(0..count).map(|i|p[i][0]*p[(i+1)%count][1]-p[i][1]*p[(i+1)%count][0]).sum::<f64>();
    if !twice_area.is_finite()||twice_area.abs()<=200.*t*t{return None;}
    let mut corner_kinds=Vec::new();let mut reflex=0;
    for i in 0..count{
        let turn=dot(cross(dirs[(i+count-1)%count],dirs[i]),f.normal)*twice_area.signum();
        if !turn.is_finite()||turn.abs()<=1e-6{return None;} // no collinear split guess
        if turn<0.{reflex+=1;corner_kinds.push(host_kind);}
        else{corner_kinds.push(cap_kind);}
    }
    // A sharp rectangular pocket belongs to the existing rule. A raised
    // rectangular island is a different polarity, not a recess.
    if !raised&&!with_islands&&!allow_rectangle&&count==4&&reflex==0&&(0..4).all(|i|dot(dirs[i],dirs[(i+1)%4]).abs()<=1e-6){return None;}
    let mut walls=Vec::new();
    for i in 0..count{
        let wall=neighbour(g,floor,rims[i],cap_kind)?;
        let p=plane(g,wall)?;
        if !clean(g,wall,floor)||g.nodes()[&wall].tolerance>t||dot(p.normal,f.normal).abs()>1e-6||
            dot(p.normal,dirs[i]).abs()>1e-6{return None;}
        walls.push(wall);
    }
    if walls.contains(&floor)||walls.iter().copied().collect::<BTreeSet<_>>().len()!=count{return None;}
    let first=rectangle(b,g,walls[0],verts[0],[dirs[0],f.normal],t)?;
    let z=if near(first.bounds[1][0],0.,t)&&first.bounds[1][1]>100.*t{f.normal}
        else if near(first.bounds[1][1],0.,t)&&first.bounds[1][0]< -100.*t{f.normal.map(|x|-x)}else{return None;};
    let depth=first.bounds[1][1]-first.bounds[1][0];
    if !depth.is_finite()||depth<=200.*t{return None;}
    let mut top=Vec::new();let mut host=None;
    for i in 0..count{
        let wall=walls[i];let r=rectangle(b,g,wall,verts[i],[dirs[i],z],t)?;
        let length=norm(sub(verts[(i+1)%count],verts[i]));
        if !near(r.bounds[0][0],0.,t)||!near(r.bounds[0][1],length,t)||
            !near(r.bounds[1][0],0.,t)||!near(r.bounds[1][1],depth,t)||r.edges[2]!=rims[i]||
            neighbour(g,wall,r.edges[0],corner_kinds[i])!=Some(walls[(i+count-1)%count])||
            neighbour(g,wall,r.edges[1],corner_kinds[(i+1)%count])!=Some(walls[(i+1)%count]){return None;}
        let h=neighbour(g,wall,r.edges[3],host_kind)?;
        if h==floor||walls.contains(&h)||host.is_some_and(|old|old!=h)||!clean(g,h,floor)||
            g.nodes()[&h].tolerance>t{return None;}
        let hp=plane(g,h)?;
        if !parallel(hp.normal,z)||!near(dot(sub(hp.origin,f.origin),z),depth,t){return None;}
        host=Some(h);top.push(r.edges[3]);
    }
    let host=host?;
    if !g.nodes()[&host].trim.has_one_closed_outer()||top.iter().copied().collect::<BTreeSet<_>>().len()!=count||
        !exact_inner(b,g,host,&top){return None;}
    let owned:BTreeSet<_>=std::iter::once(floor).chain(walls.iter().copied()).collect();
    if !with_islands&&!complete_folded_region(b,g,&owned,host,&top){return None;}
    let area=twice_area.abs()*0.5;
    if !area.is_finite()||area<=0.{return None;}
    walls.sort_unstable();rims.sort_unstable();top.sort_unstable();
    Some((walls,host,rims,top,depth,area,reflex))
}
// The floor is multiply trimmed, but the complete pocket including all
// capped islands must still be a single disk bounded by the entrance.
fn complete_island_region(b:&BRepTopology,g:&BrepAag,floor:TopologyId,owned:&BTreeSet<TopologyId>,
    host:TopologyId,rim:&[TopologyId],islands:usize)->bool{
    if islands==0||owned.len()>640||owned.contains(&host)||!owned.contains(&floor)||
        g.subgraph_components(owned).len()!=1||!exact_inner(b,g,host,rim)||!source_wire_cycle(b,g,rim){return false;}
    let wanted:BTreeSet<_>=rim.iter().copied().collect();
    let mut edges=BTreeSet::new();let mut vertices=BTreeSet::new();let mut boundary=BTreeSet::new();
    for &id in owned{
        if !clean(g,id,host){return false;}
        let Some(face)=g.face(b,id)else{return false;};
        let count=if id==floor{islands+1}else{1};
        if face.wires.len()!=count||face.wire_roles.len()!=count||
            face.wire_roles.iter().filter(|r|**r==WireRole::Outer).count()!=1||
            face.wire_roles.iter().filter(|r|**r==WireRole::Inner).count()!=count-1{return false;}
        let mut es=BTreeSet::new();let mut vs=BTreeSet::new();
        for &wid in &face.wires{
            let Some(w)=g.wire(b,wid)else{return false;};
            if !w.is_closed||!source_wire_cycle(b,g,&w.edges){return false;}
            let mut local=BTreeSet::new();
            for &edge in &w.edges{
                let Some(e)=g.edge(b,edge)else{return false;};
                if !es.insert(edge){return false;}
                local.extend(e.vertices.iter().copied());
            }
            if !vs.is_disjoint(&local){return false;}vs.extend(local);
        }
        if es!=g.face_edges(id).iter().copied().collect(){return false;}
        vertices.extend(vs);
        for edge in es{
            edges.insert(edge);
            let fs=g.edge_faces(edge);
            if fs.len()!=2||!fs.contains(&id){return false;}
            let other=if fs[0]==id{fs[1]}else{fs[0]};
            if !owned.contains(&other){
                if other!=host{return false;}
                boundary.insert(edge);
            }
        }
    }
    // Each inner wire subtracts one from the floor's Euler contribution.
    boundary==wanted&&vertices.len()+owned.len()==edges.len()+1+islands&&
        crate::topology::aag_fold::patch_vertex_fans(b,g,owned,&edges,&boundary)
}

fn planar_loop_chart(b:&BRepTopology,g:&BrepAag,edges:&[TopologyId],f:Plane,
    x:[f64;3],y:[f64;3],t:f64)->Option<Vec<[f64;2]>>{
    if !(3..=64).contains(&edges.len())||!source_wire_cycle(b,g,edges){return None;}
    let mut rows=edges.iter().map(|&id|edge_points(b,g,id,t)).collect::<Option<Vec<_>>>()?;
    let first=rows.pop()?;let start=first[0].0;let mut cur=first[1].0;
    let mut points=vec![first[0].1];
    while !rows.is_empty(){
        let i=rows.iter().position(|p|p.iter().any(|v|v.0==cur))?;
        let p=rows.swap_remove(i);let j=usize::from(p[0].0!=cur);
        points.push(p[j].1);cur=p[1-j].0;
    }
    if cur!=start||points.iter().any(|p|!near(dot(sub(*p,f.origin),f.normal),0.,t)){return None;}
    let chart:Vec<_>=points.iter().map(|p|{let d=sub(*p,f.origin);[dot(d,x),dot(d,y)]}).collect();
    crate::topology::aag_fold::simple_polygon(&chart,t).then_some(chart)
}
fn chart_area(p:&[[f64;2]])->f64{
    if p.len()<3{return 0.0;}
    let o=p[0];
    (0..p.len()).map(|i|{let a=p[i];let b=p[(i+1)%p.len()];(a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])}).sum::<f64>().abs()*0.5
}
#[cfg(test)]
#[test]
fn pocket_chart_area_is_translation_invariant(){
    let p=[[0.0,0.0],[4.0,0.0],[4.0,3.0],[0.0,3.0]];
    let q=p.map(|v|[v[0]+1.0e12,v[1]-1.0e12]);
    assert_eq!(chart_area(&p),12.0);
    assert_eq!(chart_area(&q),12.0);
    assert!(inside_chart([1.0e12+2.0,-1.0e12+1.0],&q));
}
#[cfg(test)]
#[test]
fn pocket_chart_boundary_clearance_rejects_touching_loops(){
    let a=[[0.,0.],[4.,0.],[4.,4.],[0.,4.]];
    let b=[[1.,1.],[2.,1.],[2.,2.],[1.,2.]];
    let c=[[0.,1.],[2.,1.],[2.,2.],[0.,2.]];
    assert!(charts_disjoint(&a,&b,1e-7));
    assert!(!charts_disjoint(&a,&c,1e-7));
    let mut reversed=b;reversed.reverse();
    assert!(charts_disjoint(&a,&reversed,1e-7));
    assert_eq!(chart_area(&b),chart_area(&reversed));
}
fn inside_chart(p:[f64;2],poly:&[[f64;2]])->bool{
    let mut inside=false;
    for i in 0..poly.len(){
        let a=poly[i];let b=poly[(i+1)%poly.len()];
        if (a[1]>p[1])!=(b[1]>p[1])&&p[0]<(b[0]-a[0])*(p[1]-a[1])/(b[1]-a[1])+a[0]{inside=!inside;}
    }
    inside
}
fn charts_disjoint(a:&[[f64;2]],b:&[[f64;2]],t:f64)->bool{
    if a.len()<3||b.len()<3||!t.is_finite()||t<=0.0||a.iter().chain(b).flatten().any(|v|!v.is_finite()){return false;}
    (0..a.len()).all(|i|(0..b.len()).all(|j|crate::topology::aag_fold::segment_clear(
        a[i],a[(i+1)%a.len()],b[j],b[(j+1)%b.len()],t)))
}

// Reuse the individually verified raised-island rule. Every floor inner
// loop must correspond to exactly one capped boss below the entrance;
// through holes, touching islands and unverified loops reject the parent.
fn island_pocket_records(b:&BRepTopology,g:&BrepAag,polygons:&[SupportingEvidenceRecord],scale:f64,offset:usize)
    ->Vec<SupportingEvidenceRecord>{
    let mut by_floor=BTreeMap::<TopologyId,Vec<&SupportingEvidenceRecord>>::new();
    for r in polygons.iter().filter(|r|r.family=="native_polygon_boss_candidate"&&r.host_faces.len()==1){
        by_floor.entry(r.host_faces[0]).or_default().push(r);
    }
    let mut out=Vec::new();
    for (&floor,bosses) in &by_floor{
        let inspect=||->Option<SupportingEvidenceRecord>{
            let (outer_walls,host,outer,entrance,depth,area,_)=polygon_outer(b,g,floor,false,true)?;
            let f=plane(g,floor)?;let hp=plane(g,host)?;
            let dz=dot(sub(hp.origin,f.origin),f.normal);
            let t=4.*g.nodes()[&floor].tolerance.max(1e-8);
            let p=edge_points(b,g,outer[0],t)?;
            let x=unit(sub(p[1].1,p[0].1))?;let y=cross(f.normal,x);
            let outer_chart=planar_loop_chart(b,g,&outer,f,x,y,t)?;
            let face=g.face(b,floor)?;
            let mut parts:BTreeSet<_>=outer_walls.iter().copied().collect();
            let mut charts:Vec<Vec<[f64;2]>>=Vec::new();let mut island_data=Vec::new();
            let mut island_area=0.;
            for (&wid,&role) in face.wires.iter().zip(&face.wire_roles){
                if role!=WireRole::Inner{continue;}
                let w=g.wire(b,wid)?;
                if !w.is_closed{return None;}
                let mut base=w.edges.clone();base.sort_unstable();
                let mut matches=bosses.iter().filter(|r|r.record.get("base_rim_ids").and_then(|v|v.as_array()).is_some_and(|ids|
                    ids.iter().map(|v|v.as_u64().map(TopologyId)).collect::<Option<Vec<_>>>().as_ref()==Some(&base)));
                let boss=*matches.next()?;if matches.next().is_some()||boss.defining_faces.len()!=1{return None;}
                let cap=boss.defining_faces[0];let cp=plane(g,cap)?;
                let height=dot(sub(cp.origin,f.origin),f.normal)*dz.signum();
                if !height.is_finite()||height<=200.*t||height>=depth-200.*t{return None;}
                let chart=planar_loop_chart(b,g,&base,f,x,y,t)?;
                if !chart.iter().all(|&p|inside_chart(p,&outer_chart))||!charts_disjoint(&chart,&outer_chart,t)||
                    charts.iter().any(|p|!charts_disjoint(p,&chart,t)||inside_chart(p[0],&chart)||inside_chart(chart[0],p)){return None;}
                let a=chart_area(&chart);
                if !a.is_finite()||a<=200.*t*t{return None;}
                island_area+=a;charts.push(chart);
                if !parts.insert(cap)||boss.constituent_faces.iter().any(|&id|!parts.insert(id)){return None;}
                island_data.push(serde_json::json!({"cap_face_id":cap.0,
                    "wall_ids":boss.constituent_faces.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "base_rim_ids":base.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "height_mm":height*scale,"base_area_mm2":a*scale*scale}));
            }
            let count=island_data.len();
            if count==0||count!=bosses.len()||parts.contains(&floor)||parts.contains(&host){return None;}
            let owned:BTreeSet<_>=std::iter::once(floor).chain(parts.iter().copied()).collect();
            if !complete_island_region(b,g,floor,&owned,host,&entrance,count){return None;}
            if !scale.is_finite()||scale<=0.0||!area.is_finite()||!island_area.is_finite()||area-island_area<=200.0*t*t{return None;}
            let net=(area-island_area)*scale*scale;let depth=depth*scale;
            if !net.is_finite()||net<=0.||!depth.is_finite()||depth<=0.{return None;}
            let parts:Vec<_>=parts.into_iter().collect();
            Some(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:out.len(),
                family:"native_island_pocket_candidate".into(),
                record:serde_json::json!({"depth_mm":depth,"floor_area_mm2":net,
                    "island_count":count,"islands":island_data,
                    "outer_wall_ids":outer_walls.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "floor_outer_rim_ids":outer.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "mouth_edge_ids":entrance.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "automation_eligible":false,"scope":"closed sharp planar pocket with capped islands; process not inferred"}),
                defining_faces:vec![floor],constituent_faces:parts.clone(),host_faces:vec![host],
                defining_face_indices:vec![g.face_index(floor)?],constituent_face_indices:parts.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()?,
                host_face_indices:vec![g.face_index(host)?],instance_face_groups:Vec::new(),instance_face_group_indices:Vec::new()})
        };
        if let Some(r)=inspect(){out.push(r);}
    }
    out
}

// A cross-shaped raised footprint is the exact union of two
// perpendicular rectangles with four positive arms. This is a subtype
// of the existing boss, not proof of two separate intersecting ribs.
// A perforated floor can retain its complete outer pocket geometry even
// though it is not a disk. Each inner loop must be an actual full circle
// opening onto an independently sampled inward cylinder, not a capped island.
// Exact circle-to-segment distance; no polygonal approximation of the rim.
#[cfg(test)]
#[test]
fn circular_opening_clearance_rejects_tangent_and_enclosed_centers(){
    let p=[[0.,0.],[4.,0.],[4.,4.],[0.,4.]];
    assert!(circle_clear_polygon([6.,2.],1.,&p,1e-7));
    assert!(!circle_clear_polygon([5.,2.],1.,&p,1e-7));
    assert!(!circle_clear_polygon([2.,2.],0.5,&p,1e-7));
    assert!(!circle_clear_polygon([6.,2.],f64::NAN,&p,1e-7));
}
fn circle_clear_polygon(c:[f64;2],r:f64,p:&[[f64;2]],t:f64)->bool{
    if p.len()<3||!r.is_finite()||r<=0.0||!t.is_finite()||t<=0.0||c.iter().chain(p.iter().flatten()).any(|v|!v.is_finite())||inside_chart(c,p){return false;}
    (0..p.len()).all(|i|{
        let a=p[i];let b=p[(i+1)%p.len()];let v=[b[0]-a[0],b[1]-a[1]];
        let l=v[0]*v[0]+v[1]*v[1];
        if !l.is_finite()||l<=t*t{return false;}
        let u=(((c[0]-a[0])*v[0]+(c[1]-a[1])*v[1])/l).clamp(0.,1.);
        let distance=(c[0]-a[0]-u*v[0]).hypot(c[1]-a[1]-u*v[1]);
        distance.is_finite()&&distance>r+t
    })
}
pub fn perforated_pocket_records(b:&BRepTopology,g:&BrepAag,native:&[SupportingEvidenceRecord],
    scale:f64,offset:usize)->Vec<SupportingEvidenceRecord>{
    if g.source()!=DihedralSource::Occt||!scale.is_finite()||scale<=0.{return Vec::new();}
    let mut bores=BTreeMap::new();let mut ambiguous=BTreeSet::new();
    for r in native.iter().filter(|r|r.family=="native_bore_wall"&&r.defining_faces.len()==1&&
        r.constituent_faces.is_empty()&&r.host_faces.is_empty()){
        let id=r.defining_faces[0];
        if bores.insert(id,r).is_some(){ambiguous.insert(id);}
    }
    for id in ambiguous{bores.remove(&id);}
    // Build independent leaf candidates once, indexed by their actual host.
    let mut leaves=BTreeMap::<TopologyId,Vec<(TopologyId,bool,Vec<TopologyId>,Vec<TopologyId>,f64,f64)>>::new();
    for &id in g.nodes().keys(){
        for raised in [false,true]{
            if let Some((walls,host,_,rim,height,area,_))=polygon_outer_impl(b,g,id,raised,false,true){
                leaves.entry(host).or_default().push((id,raised,walls,rim,height,area));
            }
        }
    }
    let mut out=Vec::new();
    for (&floor,node) in g.nodes(){
        if !(1..=8).contains(&node.trim.inner){continue;}
        let inspect=||->Option<SupportingEvidenceRecord>{
            use EdgeAdjacencyKind::Convex;
            use crate::topology::brep_aag::AnalyticSurface;
            let (walls,host,outer,mouth,depth,area,_)=polygon_outer(b,g,floor,false,true)?;
            let f=plane(g,floor)?;let hp=plane(g,host)?;
            let z=f.normal.map(|v|v*dot(sub(hp.origin,f.origin),f.normal).signum());
            let t=4.*node.tolerance.max(1e-8);
            let e=edge_points(b,g,outer[0],t)?;
            let x=unit(sub(e[1].1,e[0].1))?;let y=cross(f.normal,x);
            let chart=planar_loop_chart(b,g,&outer,f,x,y,t)?;
            let source=g.face(b,floor)?;
            let mut openings=Vec::new();let mut circles:Vec<([f64;2],f64,f64)>=Vec::new();
            let mut hosts=vec![host];let mut floor_edges:BTreeSet<_>=outer.iter().copied().collect();
            let mut parts:BTreeSet<_>=walls.iter().copied().collect();
            let mut polygon_charts:Vec<(Vec<[f64;2]>,f64)>=Vec::new();
            let mut branches=Vec::new();
            let mut removed=0.;
            for (&wid,&role) in source.wires.iter().zip(&source.wire_roles){
                if role!=WireRole::Inner{continue;}
                let w=g.wire(b,wid)?;
                if !w.is_closed{return None;}
                if w.edges.len()!=1{
                    let mut rim=w.edges.clone();rim.sort_unstable();
                    let mut hits=leaves.get(&floor)?.iter().filter(|row|row.3==rim);
                    let (cap,raised,leaf_walls,_,height,leaf_area)=hits.next()?;
                    if hits.next().is_some()||*cap==floor||*cap==host{return None;}
                    let local=t.max(4.*g.nodes()[cap].tolerance);
                    let cp=plane(g,*cap)?;
                    let signed=dot(sub(cp.origin,f.origin),z);
                    if !local.is_finite()||!parallel(cp.normal,z)||*height<=200.*local||
                        !near(signed,if *raised{*height}else{-*height},local)||
                        (*raised&&*height>=depth-200.*local){return None;}
                    let loop_chart=planar_loop_chart(b,g,&rim,f,x,y,local)?;
                    if !loop_chart.iter().all(|&p|inside_chart(p,&chart))||!charts_disjoint(&loop_chart,&chart,local)||
                        polygon_charts.iter().any(|(p,pt)|!charts_disjoint(p,&loop_chart,local.max(*pt))||
                            inside_chart(p[0],&loop_chart)||inside_chart(loop_chart[0],p))||
                        circles.iter().any(|(c,r,ct)|!circle_clear_polygon(*c,*r,&loop_chart,local.max(*ct))){return None;}
                    let a=chart_area(&loop_chart);
                    if !a.is_finite()||a<=200.*local*local||!near(a,*leaf_area,local*a.sqrt().max(1.)){return None;}
                    if rim.iter().any(|&id|!floor_edges.insert(id))||!parts.insert(*cap)||
                        leaf_walls.iter().any(|&id|!parts.insert(id)){return None;}
                    removed+=a;polygon_charts.push((loop_chart,local));
                    branches.push(serde_json::json!({"kind":if *raised{"island"}else{"child_pocket"},
                        "cap_face_id":cap.0,"wall_ids":leaf_walls.iter().map(|id|id.0).collect::<Vec<_>>(),
                        "rim_edge_ids":rim.iter().map(|id|id.0).collect::<Vec<_>>(),
                        "cap_edge_ids":g.face_edges(*cap).iter().map(|id|id.0).collect::<Vec<_>>(),
                        "relative_height_mm":signed*scale,"footprint_area_mm2":a*scale*scale}));
                    continue;
                }
                let id=w.edges[0];let edge=g.edge(b,id)?;
                let attr=g.edges().get(&id)?;
                let CurveGeometry::Circle{center,axis,radius, ..}=&edge.curve else{return None;};
                if !floor_edges.insert(id)||!edge.is_closed||!attr.analytic_valid||
                    edge.vertices.len()>2||!near(edge.range.end-edge.range.start,std::f64::consts::TAU,1e-6){return None;}
                let bore=neighbour(g,floor,id,Convex)?;
                let evidence=bores.get(&bore)?;
                let n=g.nodes().get(&bore)?;
                let AnalyticSurface::Cylinder{origin,axis:ba,radius:br}=n.analytic? else{return None;};
                let local=t.max(4.*n.tolerance).max(4.*edge.tolerance);
                if !clean(g,bore,floor)||hosts.contains(&bore)||walls.contains(&bore)||
                    !local.is_finite()||*radius<=200.*local||!near(br,*radius,local)||
                    !parallel(unit(axis.0)?,f.normal)||!parallel(ba,f.normal)||
                    norm(cross(sub(center.0,origin),ba))>local||
                    dot(sub(center.0,f.origin),f.normal).abs()>local{return None;}
                for &v in &edge.vertices{
                    let p=g.vertex(b,v)?;
                    if !p.tolerance.is_finite()||p.tolerance<0.||p.tolerance>local||
                        !near(norm(sub(p.point.0,center.0)),*radius,local)||
                        dot(sub(p.point.0,center.0),f.normal).abs()>local{return None;}
                }
                let p=&evidence.record;
                if p.get("interior_clear_sampled")?.as_bool()!=Some(true)||
                    !near(p.get("diameter_mm")?.as_f64()?/scale,2.*br,local){return None;}
                let c=p.get("center_mm")?.as_array()?;
                if c.len()!=3{return None;}
                let c=[c[0].as_f64()?/scale,c[1].as_f64()?/scale,c[2].as_f64()?/scale];
                let span=p.get("axial_span_mm")?.as_f64()?/scale;
                if !span.is_finite()||span<=200.*local||
                    norm(cross(sub(c,origin),ba))>local||
                    !near(dot(sub(c,center.0),z),-span*0.5,local){return None;}
                // Floor must be the independently verified open end.
                let a=p.get("axis")?.as_array()?;if a.len()!=3{return None;}
                let a=unit([a[0].as_f64()?,a[1].as_f64()?,a[2].as_f64()?])?;
                if !parallel(a,z){return None;}
                let ends=p.get("end_conditions")?.as_array()?;
                if ends.len()!=2||ends[if dot(a,z)>0.{1}else{0}].as_str()!=Some("open"){return None;}
                let d=sub(center.0,f.origin);let c=[dot(d,x),dot(d,y)];
                if !inside_chart(c,&chart){return None;}
                for i in 0..chart.len(){
                    let a=chart[i];let q=chart[(i+1)%chart.len()];
                    let v=[q[0]-a[0],q[1]-a[1]];let len=v[0]*v[0]+v[1]*v[1];
                    if len<=local*local{return None;}
                    let u=(((c[0]-a[0])*v[0]+(c[1]-a[1])*v[1])/len).clamp(0.,1.);
                    if (c[0]-a[0]-u*v[0]).hypot(c[1]-a[1]-u*v[1])<=radius+local{return None;}
                }
                if circles.iter().any(|(p,r,t)| (p[0]-c[0]).hypot(p[1]-c[1])<=r+radius+local.max(*t))||
                    polygon_charts.iter().any(|(p,pt)|!circle_clear_polygon(c,*radius,p,local.max(*pt))){return None;}
                circles.push((c,*radius,local));removed+=std::f64::consts::PI*radius*radius;
                hosts.push(bore);
                openings.push(serde_json::json!({"bore_face_id":bore.0,"rim_edge_id":id.0,"diameter_mm":2.*radius*scale}));
            }
            let has_island=branches.iter().any(|v|v["kind"]=="island");
            let has_child=branches.iter().any(|v|v["kind"]=="child_pocket");
            let kinds=usize::from(has_island)+usize::from(has_child)+usize::from(!openings.is_empty());
            let mixed=kinds>=2;
            if (!mixed&&openings.is_empty())||parts.contains(&floor)||hosts.iter().any(|id|parts.contains(id))||
                floor_edges!=g.face_edges(floor).iter().copied().collect(){return None;}
            let owned:BTreeSet<_>=std::iter::once(floor).chain(parts.iter().copied()).collect();
            let mut expected:BTreeSet<_>=mouth.iter().copied().collect();
            for opening in &openings{expected.insert(TopologyId(opening["rim_edge_id"].as_u64()?));}
            if openings.is_empty()&&!complete_island_region(b,g,floor,&owned,host,&mouth,branches.len()){return None;}
            let mut boundary=BTreeSet::new();
            for &id in &owned{
                for &edge in g.face_edges(id){
                    let fs=g.edge_faces(edge);
                    if fs.len()!=2||!fs.contains(&id)||g.edges().get(&edge)?.topology!=EdgeTopology::Manifold{return None;}
                    let other=if fs[0]==id{fs[1]}else{fs[0]};
                    if !owned.contains(&other){
                        if !hosts.contains(&other){return None;}
                        boundary.insert(edge);
                    }
                }
            }
            if boundary!=expected{return None;}
            let net=(area-removed)*scale*scale;let depth=depth*scale;
            if !net.is_finite()||net<=0.||!depth.is_finite()||depth<=0.{return None;}
            let parts:Vec<_>=parts.into_iter().collect();
            Some(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:out.len(),
                family:if mixed{"native_mixed_pocket_candidate".into()}else{"native_perforated_pocket_candidate".into()},record:serde_json::json!({
                    "depth_mm":depth,"floor_area_mm2":net,"opening_count":openings.len(),"openings":openings,
                    "branches":branches,"branch_count":branches.len(),
                    "outer_wall_ids":walls.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "mouth_host_id":host.0,"mouth_edge_ids":mouth.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "floor_outer_rim_ids":outer.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "automation_eligible":false,"scope":"complete outer pocket with independently verified floor inner loops; no removal history"}),
                defining_face_indices:vec![g.face_index(floor)?],
                constituent_face_indices:parts.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()?,
                host_face_indices:hosts.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()?,
                defining_faces:vec![floor],constituent_faces:parts,host_faces:hosts,
                instance_face_groups:Vec::new(),instance_face_group_indices:Vec::new()})
        };
        if let Some(r)=inspect(){out.push(r);}
    }
    out
}

// A recessed floor can itself support one or more deeper pockets.
// Accept only independently closed child pockets with exact inner rims
// and a complete manifold disk for the union. No virtual edges.
fn nested_pocket_records(b:&BRepTopology,g:&BrepAag,scale:f64,offset:usize)->Vec<SupportingEvidenceRecord>{
    let mut out=Vec::new();
    let mut children=BTreeMap::<TopologyId,Vec<(TopologyId,Vec<TopologyId>,Vec<TopologyId>,f64,f64)>>::new();
    for &id in g.nodes().keys(){
        if let Some((walls,host,_,mouth,depth,area,_))=polygon_outer_impl(b,g,id,false,false,true){
            children.entry(host).or_default().push((id,walls,mouth,depth,area));
        }
    }
    for (&floor,rows) in &children{
        let inspect=||->Option<SupportingEvidenceRecord>{
            let (walls,host,outer,mouth,depth,area,_)=polygon_outer(b,g,floor,false,true)?;
            let f=plane(g,floor)?;let hp=plane(g,host)?;
            let z=f.normal.map(|v|v*dot(sub(hp.origin,f.origin),f.normal).signum());
            let t=4.*g.nodes()[&floor].tolerance.max(1e-8);
            let e=edge_points(b,g,outer[0],t)?;
            let x=unit(sub(e[1].1,e[0].1))?;let y=cross(f.normal,x);
            let outer_chart=planar_loop_chart(b,g,&outer,f,x,y,t)?;
            let face=g.face(b,floor)?;
            let mut parts:BTreeSet<_>=walls.iter().copied().collect();
            let mut charts:Vec<Vec<[f64;2]>>=Vec::new();
            let mut data=Vec::new();let mut removed=0.;
            for (&wid,&role) in face.wires.iter().zip(&face.wire_roles){
                if role!=WireRole::Inner{continue;}
                let w=g.wire(b,wid)?;if !w.is_closed{return None;}
                let mut rim=w.edges.clone();rim.sort_unstable();
                let mut hits=rows.iter().filter(|row|row.2==rim);
                let (child,child_walls,_,drop,child_area)=hits.next()?;
                if hits.next().is_some(){return None;}
                let local=t.max(4.*g.nodes()[child].tolerance);
                let cp=plane(g,*child)?;
                if !local.is_finite()||!parallel(cp.normal,z)||
                    !near(dot(sub(cp.origin,f.origin),z),-*drop,local)||*drop<=200.*local{return None;}
                let chart=planar_loop_chart(b,g,&rim,f,x,y,local)?;
                if !chart.iter().all(|&p|inside_chart(p,&outer_chart))||
                    !charts_disjoint(&chart,&outer_chart,local)||
                    charts.iter().any(|p|!charts_disjoint(p,&chart,local)||inside_chart(p[0],&chart)||inside_chart(chart[0],p)){return None;}
                let a=chart_area(&chart);
                if !a.is_finite()||a<=200.*local*local||!near(a,*child_area,local*a.sqrt().max(1.)){return None;}
                if !parts.insert(*child)||child_walls.iter().any(|&id|!parts.insert(id)){return None;}
                removed+=a;charts.push(chart);
                let floor_edges=g.face_edges(*child).to_vec();
                data.push(serde_json::json!({"floor_face_id":child.0,
                    "wall_ids":child_walls.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "mouth_edge_ids":rim.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "floor_edge_ids":floor_edges.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "additional_depth_mm":drop*scale,"floor_area_mm2":a*scale*scale}));
            }
            if data.is_empty()||data.len()!=rows.len()||parts.contains(&floor)||parts.contains(&host){return None;}
            let owned:BTreeSet<_>=std::iter::once(floor).chain(parts.iter().copied()).collect();
            if !complete_island_region(b,g,floor,&owned,host,&mouth,data.len()){return None;}
            let net=(area-removed)*scale*scale;let depth=depth*scale;
            if !net.is_finite()||net<=0.||!depth.is_finite()||depth<=0.{return None;}
            let parts:Vec<_>=parts.into_iter().collect();
            Some(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:out.len(),
                family:"native_nested_pocket_candidate".into(),record:serde_json::json!({
                    "depth_mm":depth,"floor_area_mm2":net,"child_count":data.len(),"children":data,
                    "outer_wall_ids":walls.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "floor_outer_rim_ids":outer.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "mouth_edge_ids":mouth.iter().map(|id|id.0).collect::<Vec<_>>(),
                    "automation_eligible":false,"scope":"two-level closed polygonal pockets; verified child rims; no machining history"}),
                defining_faces:vec![floor],constituent_faces:parts.clone(),host_faces:vec![host],
                defining_face_indices:vec![g.face_index(floor)?],
                constituent_face_indices:parts.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()?,
                host_face_indices:vec![g.face_index(host)?],instance_face_groups:Vec::new(),instance_face_group_indices:Vec::new()})
        };
        if let Some(r)=inspect(){out.push(r);}
    }
    out
}

fn cross_footprint(chart:&[[f64;2]],t:f64)->Option<[[f64;2];2]>{
    if chart.len()!=12||!crate::topology::aag_fold::simple_polygon(chart,t){return None;}
    let levels=|axis:usize|->Option<Vec<f64>>{
        let mut values:Vec<_>=chart.iter().map(|p|p[axis]).collect();
        values.sort_by(f64::total_cmp);
        let mut out:Vec<f64>=Vec::new();
        for v in values{
            if !v.is_finite(){return None;}
            if out.last().is_none_or(|old|(v-*old).abs()>t){out.push(v);}
        }
        if out.len()!=4||out.windows(2).any(|w|w[1]-w[0]<=200.*t){return None;}
        Some(out)
    };
    let x=levels(0)?;let y=levels(1)?;
    let grid:Vec<_>=chart.iter().map(|p|Some((
        x.iter().position(|v|near(*v,p[0],t))?,
        y.iter().position(|v|near(*v,p[1],t))?))).collect::<Option<_>>()?;
    let expected=[(1,0),(2,0),(2,1),(3,1),(3,2),(2,2),(2,3),(1,3),(1,2),(0,2),(0,1),(1,1)];
    let edges=|points:&[(usize,usize)]|->BTreeSet<_>{
        (0..points.len()).map(|i|{
            let a=points[i];let b=points[(i+1)%points.len()];(a.min(b),a.max(b))
        }).collect()
    };
    if grid.iter().copied().collect::<BTreeSet<_>>().len()!=12||edges(&grid)!=edges(&expected){return None;}
    // Rows are [span,width], ordered by span then width for stable
    // evidence even when a different rim supplies the local axis.
    let mut dims=[[x[3]-x[0],y[2]-y[1]],[y[3]-y[0],x[2]-x[1]]];
    dims.sort_by(|a,b|a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    Some(dims)
}

fn polygon_records(b:&BRepTopology,g:&BrepAag,scale:f64,offset:usize)->Vec<SupportingEvidenceRecord>{
    let mut out=Vec::new();
    for &floor in g.nodes().keys(){
        for raised in [false,true]{
        let Some((walls,host,rims,top,depth,area,reflex))=polygon(b,g,floor,raised)else{continue;};
        let cross=(||->Option<[[f64;2];2]>{
            if !raised||reflex!=4||rims.len()!=12{return None;}
            let f=plane(g,floor)?;let t=4.*g.nodes()[&floor].tolerance.max(1e-8);
            let e=edge_points(b,g,rims[0],t)?;
            let x=unit(sub(e[1].1,e[0].1))?;let y=cross(f.normal,x);
            let chart=planar_loop_chart(b,g,&rims,f,x,y,t)?;
            let dims=cross_footprint(&chart,t)?.map(|row|row.map(|v|v*scale));
            dims.iter().flatten().all(|v|v.is_finite()&&*v>0.).then_some(dims)
        })();
        let depth=depth*scale;let area=area*scale*scale;
        if !depth.is_finite()||depth<=0.||!area.is_finite()||area<=0.{continue;}
        let Some(d)=g.face_index(floor)else{continue;};
        let Some(h)=g.face_index(host)else{continue;};
        let Some(p)=walls.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()else{continue;};
        out.push(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:out.len(),
            family:(if raised{"native_polygon_boss_candidate"}else if reflex>0{"native_nonconvex_polygon_pocket"}else{"native_convex_polygon_pocket"}).into(),record:serde_json::json!({
                "backend":"OCCT/CAD-IR","side_count":walls.len(),"reflex_corner_count":reflex,
                "cross_footprint_span_width_mm":cross,
                "raised_subtype":if cross.is_some(){Some("orthogonal_cross_footprint_candidate")}else{None},
                "depth_mm":if raised{None}else{Some(depth)},"floor_area_mm2":if raised{None}else{Some(area)},
                "height_mm":if raised{Some(depth)}else{None},"cap_area_mm2":if raised{Some(area)}else{None},
                "automation_eligible":false,
                "open_end_count":0,
                "floor_rim_ids":if raised{None}else{Some(rims.iter().map(|id|id.0).collect::<Vec<_>>())},
                "top_rim_ids":if raised{None}else{Some(top.iter().map(|id|id.0).collect::<Vec<_>>())},
                "cap_rim_ids":if raised{Some(rims.iter().map(|id|id.0).collect::<Vec<_>>())}else{None},
                "base_rim_ids":if raised{Some(top.iter().map(|id|id.0).collect::<Vec<_>>())}else{None},
                "scope":if raised{"closed polygonal raised island candidate; no manufacturing intent inferred"}else{"closed polygonal flat-floor pocket; actual vertical wall trims; no tool accessibility inference"}}),
            defining_face_indices:vec![d],constituent_face_indices:p,host_face_indices:vec![h],
            instance_face_group_indices:Vec::new(),defining_faces:vec![floor],constituent_faces:walls,
            host_faces:vec![host],instance_face_groups:Vec::new()});
        }
    }
    out
}


// Order a chain of physical straight contacts by longitudinal coordinate.
// Coincident positions without the same source vertex do not close a seam.
type ContactEnds = [(TopologyId,[f64;3]);2];
fn ordered_contact(mut p:ContactEnds,origin:[f64;3],axis:[f64;3],t:f64)->Option<ContactEnds>{
    let a=dot(sub(p[0].1,origin),axis);let b=dot(sub(p[1].1,origin),axis);
    if !a.is_finite()||!b.is_finite()||(a-b).abs()<=200.*t||
        norm(cross(sub(p[1].1,p[0].1),axis))>t{return None;}
    if a>b{p.swap(0,1);}
    Some(p)
}
fn joined_contacts(rows:&mut [(TopologyId,ContactEnds,ContactEnds)],origin:[f64;3],axis:[f64;3],t:f64)
    ->Option<(ContactEnds,ContactEnds)>{
    if rows.is_empty()||rows.iter().map(|r|r.0).collect::<BTreeSet<_>>().len()!=rows.len(){return None;}
    for (_,p,q) in rows.iter_mut(){
        *p=ordered_contact(*p,origin,axis,t)?;
        *q=ordered_contact(*q,origin,axis,t)?;
        if (0..2).any(|i|!near(dot(sub(p[i].1,origin),axis),dot(sub(q[i].1,origin),axis),t)){return None;}
    }
    rows.sort_by(|a,b|dot(sub(a.1[0].1,origin),axis).total_cmp(&dot(sub(b.1[0].1,origin),axis)));
    let first=rows.first()?;let last=rows.last()?;
    for pair in rows.windows(2){
        let (a,b)=(&pair[0],&pair[1]);
        if a.1[1].0!=b.1[0].0||a.2[1].0!=b.2[0].0||
            norm(sub(a.1[1].1,b.1[0].1))>t||norm(sub(a.2[1].1,b.2[0].1))>t{return None;}
    }
    // Bound accumulated transverse drift across a long split chain.
    if rows.iter().any(|(_,p,q)|p.iter().any(|v|norm(cross(sub(v.1,first.1[0].1),axis))>t)||
        q.iter().any(|v|norm(cross(sub(v.1,first.2[0].1),axis))>t)){return None;}
    Some(([first.1[0],last.1[1]],[first.2[0],last.2[1]]))
}

// Recover paired physical contact chains for either a concave floor or a
// convex mouth. Smooth fillets remain hypotheses, not signed sharp edges.
fn folded_contact_pair(b:&BRepTopology,g:&BrepAag,fold:&crate::topology::aag_fold::FoldedAag,
    first:TopologyId,second:TopologyId,origin:[f64;3],axis:[f64;3],t:f64,sharp:EdgeAdjacencyKind)
    ->Option<(ContactEnds,ContactEnds,Vec<TopologyId>)>{
    use crate::topology::aag_fold::{Connection,TransitionKind};
    let mut ids=Vec::new();
    let (p,q)=match fold.connection(first,second)?{
        Connection::Real(edges)=>{
            if edges.len()!=1||neighbour(g,first,edges[0],sharp)!=Some(second){return None;}
            let p=edge_points(b,g,edges[0],t)?;(p,p)
        }
        Connection::Inferred(bridges)=>{
            // Separate bridges for the same hosts may be unrelated.
            // Only a single independently verified native group is joined.
            if bridges.len()!=1{return None;}
            let br=&bridges[0];
            if br.suppressed.is_empty()||br.suppressed.iter().copied().collect::<BTreeSet<_>>().len()!=br.suppressed.len()||br.host_contacts.len()!=2*br.suppressed.len(){return None;}
            if br.kind==TransitionKind::Chamfer&&br.host_contacts.iter().flat_map(|c|&c.edges)
                .any(|e|g.dihedrals().get(e)!=Some(&sharp)){return None;}
            let mut rows=Vec::new();
            for &id in &br.suppressed{
                let contact=|host|->Option<ContactEnds>{
                    let mut cs=br.host_contacts.iter().filter(|c|c.transition==id&&c.neighbor==host);
                    let c=cs.next()?;
                    if cs.next().is_some()||c.edges.len()!=1{return None;}
                    edge_points(b,g,c.edges[0],t)
                };
                rows.push((id,contact(first)?,contact(second)?));
            }
            let ends=joined_contacts(&mut rows,origin,axis,t)?;
            // Both host chains must cross the very same physical
            // seam between each consecutive pair of transition faces.
            for pair in rows.windows(2){
                let (a,c)=(&pair[0],&pair[1]);
                let mut seams=br.internal_seams.iter().filter(|s|
                    (s.transition==a.0&&s.neighbor==c.0)||(s.transition==c.0&&s.neighbor==a.0));
                let seam=seams.next()?;
                if seams.next().is_some()||seam.edges.len()!=1{return None;}
                let e=g.edge(b,seam.edges[0])?;
                if a.1[1].0==a.2[1].0||e.vertices.len()!=2||
                    !e.vertices.contains(&a.1[1].0)||!e.vertices.contains(&a.2[1].0){return None;}
            }
            ids.extend(br.suppressed.iter().copied());
            ends
        }
    };
    Some((ordered_contact(p,origin,axis,t)?,ordered_contact(q,origin,axis,t)?,ids))
}

#[derive(Debug)]
struct MouthSide{
    host:TopologyId,
    transitions:Vec<TopologyId>,
    depth:f64,
    host_ends:ContactEnds,
}
// Verify the local straight upper boundary only, not a closed mouth loop.
// Distinct floor and mouth transition groups may share the visible wall,
// but must never reuse a suppressed face.
fn folded_mouth_side(b:&BRepTopology,g:&BrepAag,fold:&crate::topology::aag_fold::FoldedAag,
    floor:TopologyId,wall:TopologyId,f:Plane,x:[f64;3],y:[f64;3],wall_x:f64,other_x:f64,
    span:[f64;2],sign:f64,bottom_height:f64,bottom_ids:&[TopologyId],t:f64,work:&mut usize)->Option<MouthSide>{
    let height=|p:[f64;3]|dot(sub(p,f.origin),f.normal)*sign;
    let mut maximum=0_f64;
    for &edge in g.face_edges(wall){
        for &v in &g.edge(b,edge)?.vertices{
            let z=height(g.vertex(b,v)?.point.0);
            if !z.is_finite(){return None;}maximum=maximum.max(z);
        }
    }
    let mut result=None;
    for host in fold.neighbours(wall,true){
        if *work>=500_000{return None;}*work+=1;
        if host==floor||!clean(g,host,floor)||g.nodes()[&host].tolerance>t{continue;}
        let Some(h)=plane(g,host)else{continue;};
        if !parallel(h.normal,f.normal){continue;}
        let depth=height(h.origin);
        if !depth.is_finite()||depth<=bottom_height+200.*t{continue;}
        let Some((p,q,ids))=folded_contact_pair(b,g,fold,wall,host,f.origin,y,t,EdgeAdjacencyKind::Convex)else{continue;};
        if ids.iter().any(|id|bottom_ids.contains(id)){continue;}
        // A direct upper rim may extend past a bottom station when an
        // independent end-wall mouth blend is present. These extensions
        // must subsequently be certified by the end-wall verifier.
        let along=|v:[f64;3]|dot(sub(v,f.origin),y);
        if (0..2).any(|i|{
            let u=along(p[i].1);let v=along(q[i].1);
            !near(u,v,t)||(!near(u,span[i],t)&&
                (!ids.is_empty()||if i==0{u>=span[i]-t}else{u<=span[i]+t}))||
            !near(dot(sub(p[i].1,f.origin),x),wall_x,t)||
            !near(height(p[i].1),maximum,t)||!near(height(q[i].1),depth,t)
        }){continue;}
        if maximum<=bottom_height+200.*t{continue;}
        // A mouth blend must move outward from the channel and upward from
        // the wall contact; a direct sharp edge has neither offset.
        let outward=(wall_x-other_x).signum();
        let good=if ids.is_empty(){near(depth,maximum,t)&&q.iter().all(|v|near(dot(sub(v.1,f.origin),x),wall_x,t))}
            else{depth>maximum+t&&q.iter().all(|v|(dot(sub(v.1,f.origin),x)-wall_x)*outward>t)};
        if !good{continue;}
        if result.is_some(){return None;} // Ambiguous competing upper hosts.
        result=Some(MouthSide{host,transitions:ids,depth,host_ends:q});
    }
    result
}

// Closed-wire metadata alone cannot certify a physical boundary. Require
// a single connected, non-branching source-vertex cycle. No position welds.
fn source_wire_cycle(b:&BRepTopology,g:&BrepAag,edges:&[TopologyId])->bool{
    if edges.len()<3||edges.len()>4096{return false;}
    let mut graph=BTreeMap::<TopologyId,Vec<TopologyId>>::new();
    let mut unique=BTreeSet::new();
    for &id in edges{
        let Some(e)=g.edge(b,id)else{return false;};
        if !unique.insert(id)||e.is_closed||e.vertices.len()!=2||e.vertices[0]==e.vertices[1]{return false;}
        let a=e.vertices[0];let c=e.vertices[1];
        if !e.range.start.is_finite()||!e.range.end.is_finite()||e.range.start==e.range.end{return false;}
        if [a,c].iter().any(|&id|g.vertex(b,id).is_none_or(|v|v.point.0.iter().any(|x|!x.is_finite()))){return false;}
        graph.entry(a).or_default().push(c);graph.entry(c).or_default().push(a);
    }
    if graph.len()!=edges.len()||graph.values().any(|n|n.len()!=2||n[0]==n[1]){return false;}
    let Some(&start)=graph.keys().next()else{return false;};
    let mut seen=BTreeSet::new();let mut stack=vec![start];
    while let Some(v)=stack.pop(){
        if seen.insert(v){stack.extend(graph[&v].iter().copied());}
    }
    seen.len()==graph.len()
}

// Terminal curves are allowed only on their own certified cylindrical
// transition face. Circular CAD-IR carriers lack an oriented arc frame:
// validate the minor quarter trim and source vertices, not sweep sense.
fn terminal_contact_points(b:&BRepTopology,g:&BrepAag,id:TopologyId,face:TopologyId,
    axis:[f64;3],t:f64)->Option<ContactEnds>{
    if !t.is_finite()||t<=0.||!g.face_edges(face).contains(&id){return None;}
    let carrier=g.nodes().get(&face)?.analytic?;
    // A transverse line on a cylinder would be a chord, not an actual
    // cylindrical trim. Do not silently accept imported chord geometry.
    if matches!(carrier,AnalyticSurface::Plane{..}){return edge_points(b,g,id,t);}
    let e=g.edge(b,id)?;
    let CurveGeometry::Circle{center,axis:ca,radius, ..}=&e.curve else{return None;};
    let AnalyticSurface::Cylinder{origin,axis:sa,radius:sr}=carrier else{return None;};
    let ca=unit(ca.0)?;
    if !parallel(ca,axis)||!parallel(sa,axis)||!near(*radius,sr,t)||
        !radius.is_finite()||*radius<=200.*t||center.0.iter().any(|v|!v.is_finite())||
        norm(cross(sub(center.0,origin),sa))>t||
        e.is_closed||e.vertices.len()!=2||e.vertices[0]==e.vertices[1]||
        !e.tolerance.is_finite()||e.tolerance<0.||e.tolerance>t||
        !near(e.range.end-e.range.start,std::f64::consts::FRAC_PI_2,1e-6){return None;}
    let mut out=[(TopologyId(0),[0.;3]);2];
    let mut radial=[[0.;3];2];
    for (i,&vid) in e.vertices.iter().enumerate(){
        let v=g.vertex(b,vid)?;
        if !v.tolerance.is_finite()||v.tolerance<0.||v.tolerance>t||
            v.point.0.iter().any(|p|!p.is_finite()){return None;}
        let d=sub(v.point.0,center.0);
        if dot(d,ca).abs()>t||!near(norm(d),*radius,t){return None;}
        radial[i]=unit(d)?;out[i]=(vid,v.point.0);
    }
    if dot(radial[0],radial[1]).abs()>1e-6{return None;}
    Some(out)
}

// An open terminal is supported by a single real external planar face.
// The notch must run through the ordered cross-section roles on its outer
// wire, joining the two verified mouth contacts by source vertex identity.
// Accept straight trims and verified quarter-circle cylindrical terminal trims.
fn folded_open_end(b:&BRepTopology,g:&BrepAag,floor:TopologyId,roles:&[Vec<TopologyId>],
    a:&MouthSide,c:&MouthSide,origin:[f64;3],axis:[f64;3],end:usize,station:f64,t:f64)->Option<TopologyId>{
    use EdgeAdjacencyKind::Convex;
    let on_end=|p:&ContactEnds|p.iter().all(|v|near(dot(sub(v.1,origin),axis),station,t));
    let mut candidates=Vec::new();
    for &edge in g.face_edges(floor){
        let Some(p)=edge_points(b,g,edge,t)else{continue;};
        if !on_end(&p){continue;}
        let Some(face)=neighbour(g,floor,edge,Convex)else{continue;};
        if clean(g,face,floor)&&g.nodes()[&face].tolerance<=t&&
            plane(g,face).is_some_and(|p|parallel(p.normal,axis)&&near(dot(sub(p.origin,origin),axis),station,t))&&
            wire_contains(b,g,face,edge,WireRole::Outer){candidates.push(face);}
    }
    if candidates.len()!=1{return None;}
    let host=candidates[0];
    if roles.iter().flatten().any(|&id|id==host)||host==a.host||host==c.host{return None;}
    let face=g.face(b,host)?;
    // Exactly one outer wire; a closed inner loop is not an open notch.
    let outer:Vec<_>=face.wires.iter().enumerate().filter(|(i,_)|face.wire_roles.get(*i)==Some(&WireRole::Outer)).collect();
    if outer.len()!=1{return None;}
    let w=g.wire(b,*outer[0].1)?;
    if !w.is_closed||!source_wire_cycle(b,g,&w.edges){return None;}
    let outer_edges:BTreeSet<_>=w.edges.iter().copied().collect();
    let terminal=|id:TopologyId,vertex:TopologyId|->Option<TopologyId>{
        let mut found=None;
        for &e in g.shared_edges(id,host){
            if !outer_edges.contains(&e)||neighbour(g,id,e,Convex)!=Some(host){continue;}
            let Some(p)=edge_points(b,g,e,t)else{continue;};
            if on_end(&p)&&p.iter().any(|v|v.0==vertex){
                if found.replace(e).is_some(){return None;}
            }
        }
        found
    };
    let start=a.host_ends[end].0;let finish=c.host_ends[end].0;
    if start==finish{return None;}
    let first=terminal(a.host,start)?;let last=terminal(c.host,finish)?;
    if first==last{return None;}
    let mut used=BTreeSet::from([first,last]);let mut vertices=BTreeSet::from([start]);
    let mut current=start;
    for group in roles{
        if group.is_empty(){continue;}
        let mut selected=None;
        for &id in group{
            for &e in g.shared_edges(id,host){
                if !outer_edges.contains(&e)||neighbour(g,id,e,Convex)!=Some(host){continue;}
                let Some(p)=terminal_contact_points(b,g,e,id,axis,t)else{continue;};
                if !on_end(&p){continue;}
                // A split group must have exactly one physical terminal edge.
                if selected.replace((e,p)).is_some(){return None;}
            }
        }
        let (e,p)=selected?;
        if !used.insert(e){return None;}
        current=if p[0].0==current{p[1].0}else if p[1].0==current{p[0].0}else{return None;};
        if !vertices.insert(current){return None;}
    }
    if current!=finish{return None;}
    Some(host)
}

// Narrow end-wall mouth blend: one planar chamfer or cylindrical quarter fillet, direct
// side-mouth rims, and four real boundary edges. Corner patches, multiple
// interacting blends and unsupported curve trims are not reconstructed.
fn end_mouth_blend(b:&BRepTopology,g:&BrepAag,fold:&crate::topology::aag_fold::FoldedAag,
    end_wall:TopologyId,walls:[TopologyId;2],a:&MouthSide,c:&MouthSide,
    f:Plane,axis:[f64;3],sign:f64,end:usize,station:f64,t:f64)
    ->Option<([TopologyId;2],TopologyId,TopologyId,TopologyId)>{
    use crate::topology::aag_fold::{Connection,TransitionKind};
    use EdgeAdjacencyKind::{Concave,Convex};
    if !a.transitions.is_empty()||!c.transitions.is_empty()||a.host!=c.host{return None;}
    let mouth=[a.host_ends[end],c.host_ends[end]];
    let cross_axis=unit(sub(mouth[1].1,mouth[0].1))?;
    if dot(cross_axis,axis).abs()>1e-6||dot(cross_axis,f.normal).abs()>1e-6{return None;}
    let Connection::Inferred(bridges)=fold.connection(end_wall,a.host)? else{return None;};
    if bridges.len()!=1||bridges[0].suppressed.len()!=1{return None;}
    let kind=bridges[0].kind;
    let blend=bridges[0].suppressed[0];
    if !clean(g,blend,end_wall)||g.nodes()[&blend].tolerance>t{return None;}
    let (lower,upper,ids)=folded_contact_pair(b,g,fold,end_wall,a.host,f.origin,cross_axis,t,Convex)?;
    if ids.as_slice()!=[blend]||upper[0].0!=mouth[0].0||upper[1].0!=mouth[1].0{return None;}
    let height=|p:[f64;3]|dot(sub(p,f.origin),f.normal)*sign;
    let outward=if end==0{-1.}else{1.};
    let low_height=height(lower[0].1);
    if !low_height.is_finite()||low_height<=200.*t||low_height>=a.depth-200.*t{return None;}
    let host_kind=match kind{
        TransitionKind::Chamfer=>{
            let blend_plane=plane(g,blend)?;
            if lower.iter().chain(upper.iter()).any(|v|
                !near(dot(sub(v.1,blend_plane.origin),blend_plane.normal),0.,t)){return None;}
            if dot(blend_plane.normal,cross_axis).abs()>1e-6||
                dot(blend_plane.normal,axis).abs()<=1e-6||
                dot(blend_plane.normal,f.normal).abs()<=1e-6{return None;}
            Convex
        }
        TransitionKind::Fillet=>{
            let AnalyticSurface::Cylinder{origin,axis:ca,radius}=g.nodes().get(&blend)?.analytic? else{return None;};
            if !parallel(ca,cross_axis)||!radius.is_finite()||radius<=200.*t{return None;}
            let ep=plane(g,end_wall)?;
            // For a quarter fillet the generators must lie on the
            // cylinder and be tangent to the two physical host planes.
            // Check the signed offsets as well as unsigned tangency.
            for i in 0..2{
                let radial=|p:[f64;3]|{
                    let d=sub(p,origin);let k=dot(d,ca);
                    std::array::from_fn(|j|d[j]-ca[j]*k)
                };
                let l=radial(lower[i].1);let u=radial(upper[i].1);
                if !near(norm(l),radius,t)||!near(norm(u),radius,t)||
                    !parallel(unit(l)?,ep.normal)||!parallel(unit(u)?,f.normal)||
                    !near(dot(sub(upper[i].1,lower[i].1),axis)*outward,radius,t)||
                    !near(a.depth-low_height,radius,t)||
                    !near(dot(l,axis)*outward,-radius,t)||
                    !near(dot(u,f.normal)*sign,radius,t){return None;}
            }
            EdgeAdjacencyKind::Smooth
        }
    };
    for i in 0..2{
        if !near(dot(sub(lower[i].1,f.origin),axis),station,t)||
            (dot(sub(upper[i].1,f.origin),axis)-station)*outward<=t||
            !near(height(lower[i].1),low_height,t)||!near(height(upper[i].1),a.depth,t){return None;}
        let p=plane(g,walls[i])?;
        if [lower[i].1,upper[i].1].iter().any(|v|dot(sub(*v,p.origin),p.normal).abs()>t){return None;}
    }
    let face=g.face(b,blend)?;
    if face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{return None;}
    let w=g.wire(b,face.wires[0])?;
    if !w.is_closed||w.edges.len()!=4||!source_wire_cycle(b,g,&w.edges){return None;}
    let one_edge=|other:TopologyId,vertices:[TopologyId;2],kind:EdgeAdjacencyKind|->Option<TopologyId>{
        let es=g.shared_edges(blend,other);
        if es.len()!=1||neighbour(g,blend,es[0],kind)!=Some(other){return None;}
        let p=if other==walls[0]||other==walls[1]{
            terminal_contact_points(b,g,es[0],blend,cross_axis,t)?
        }else{edge_points(b,g,es[0],t)?};
        if !p.iter().any(|v|v.0==vertices[0])||!p.iter().any(|v|v.0==vertices[1]){return None;}
        Some(es[0])
    };
    let bottom=one_edge(end_wall,[lower[0].0,lower[1].0],host_kind)?;
    let top=one_edge(a.host,[upper[0].0,upper[1].0],host_kind)?;
    let side0=one_edge(walls[0],[lower[0].0,upper[0].0],Concave)?;
    let side1=one_edge(walls[1],[lower[1].0,upper[1].0],Concave)?;
    let expected=BTreeSet::from([bottom,top,side0,side1]);
    if expected.len()!=4||expected!=w.edges.iter().copied().collect()||
        expected!=g.face_edges(blend).iter().copied().collect(){return None;}
    Some(([lower[0].0,lower[1].0],bottom,top,blend))
}

// A closed terminal is a real inner wall, not the absence of an open
// terminal. Side mouth and bottom blends may terminate against a planar
// end wall; a blend across the end wall itself needs separate evidence.
#[derive(Clone,Copy,Debug)]
struct ClosedEnd{face:TopologyId,rim:TopologyId,transition:Option<TopologyId>,bottom_transition:Option<TopologyId>}
fn folded_closed_end(b:&BRepTopology,g:&BrepAag,fold:&crate::topology::aag_fold::FoldedAag,
    floor:TopologyId,roles:&[Vec<TopologyId>],a:&MouthSide,c:&MouthSide,
    f:Plane,axis:[f64;3],sign:f64,end:usize,station:f64,t:f64)->Option<ClosedEnd>{
    use EdgeAdjacencyKind::{Concave,Convex};
    let origin=f.origin;
    if a.host!=c.host{return None;}
    let on_end=|p:&ContactEnds|p.iter().all(|v|near(dot(sub(v.1,origin),axis),station,t));
    let mut candidates=BTreeSet::new();
    for &edge in g.face_edges(floor){
        let Some(p)=edge_points(b,g,edge,t)else{continue;};
        if !on_end(&p){continue;}
        let Some(id)=neighbour(g,floor,edge,Concave)else{continue;};
        if fold.is_visible(id)&&clean(g,id,floor)&&g.nodes()[&id].tolerance<=t&&
            plane(g,id).is_some_and(|p|parallel(p.normal,axis)&&near(dot(sub(p.origin,origin),axis),station,t)){
            candidates.insert(id);
        }
    }
    if candidates.len()!=1{return None;}
    let host=*candidates.iter().next()?;
    if host==a.host||roles.iter().flatten().any(|&id|id==host){return None;}
    let face=g.face(b,host)?;
    if face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{return None;}
    let w=g.wire(b,face.wires[0])?;
    if !w.is_closed||!source_wire_cycle(b,g,&w.edges){return None;}
    let outer:BTreeSet<_>=w.edges.iter().copied().collect();
    if outer!=g.face_edges(host).iter().copied().collect(){return None;}
    let direct=[a.host_ends[end],c.host_ends[end]].iter()
        .all(|v|near(dot(sub(v.1,origin),axis),station,t));
    let (start,finish,blend)=if direct{
        (a.host_ends[end].0,c.host_ends[end].0,None)
    }else{
        let walls=[*roles.get(1)?.first()?,*roles.get(5)?.first()?];
        let (vs,lower,upper,id)=end_mouth_blend(b,g,fold,host,walls,a,c,f,axis,sign,end,station,t)?;
        (vs[0],vs[1],Some((lower,upper,id)))
    };
    if start==finish{return None;}
    let mut current=start;let mut visited=BTreeSet::from([start]);let mut used=BTreeSet::new();
    for group in roles{
        if group.is_empty(){continue;}
        let mut selected=None;
        for &id in group{
            for &edge in g.shared_edges(id,host){
                if !outer.contains(&edge)||neighbour(g,id,edge,Concave)!=Some(host){continue;}
                let Some(p)=terminal_contact_points(b,g,edge,id,axis,t)else{continue;};
                if !on_end(&p){continue;}
                if selected.replace((edge,p)).is_some(){return None;}
            }
        }
        let (edge,p)=selected?;
        if !used.insert(edge){return None;}
        current=if p[0].0==current{p[1].0}else if p[1].0==current{p[0].0}else{return None;};
        if !visited.insert(current){return None;}
    }
    if current!=finish{return None;}
    if let Some((lower,upper,id))=blend{
        if !used.insert(lower)||used!=outer{return None;}
        return Some(ClosedEnd{face:host,rim:upper,transition:Some(id),bottom_transition:None});
    }
    let mut rim=None;
    for &edge in g.shared_edges(host,a.host){
        if !outer.contains(&edge)||neighbour(g,host,edge,Convex)!=Some(a.host){continue;}
        let Some(p)=edge_points(b,g,edge,t)else{continue;};
        if !on_end(&p)||!p.iter().any(|v|v.0==start)||!p.iter().any(|v|v.0==finish){continue;}
        if rim.replace(edge).is_some(){return None;}
    }
    let rim=rim?;
    if !used.insert(rim)||used!=outer{return None;}
    Some(ClosedEnd{face:host,rim,transition:None,bottom_transition:None})
}

// End-floor blends move the physical floor contact inward. Accept a
// single planar chamfer or cylindrical quarter fillet only, with sharp
// side-floor and side-mouth rails. Intersecting corner patches are not
// inferred from a virtual adjacency.
fn folded_bottom_end(b:&BRepTopology,g:&BrepAag,fold:&crate::topology::aag_fold::FoldedAag,
    floor:TopologyId,roles:&[Vec<TopologyId>],a:&MouthSide,c:&MouthSide,
    f:Plane,axis:[f64;3],sign:f64,end:usize,station:f64,t:f64)->Option<ClosedEnd>{
    use crate::topology::aag_fold::{Connection,TransitionKind};
    use EdgeAdjacencyKind::{Concave,Convex,Smooth};
    if a.host!=c.host||!a.transitions.is_empty()||!c.transitions.is_empty()||
        !roles.get(2)?.is_empty()||!roles.get(4)?.is_empty(){return None;}
    let walls=[*roles.get(1)?.first()?,*roles.get(5)?.first()?];
    let mouth=[a.host_ends[end],c.host_ends[end]];
    let x=unit(sub(mouth[1].1,mouth[0].1))?;
    if dot(x,axis).abs()>1e-6||dot(x,f.normal).abs()>1e-6{return None;}
    let station_of=|p:[f64;3]|dot(sub(p,f.origin),axis);
    let height=|p:[f64;3]|dot(sub(p,f.origin),f.normal)*sign;
    let wall_station=station_of(mouth[0].1);
    let outward=if end==0{-1.}else{1.};
    let offset=(wall_station-station)*outward;
    if !offset.is_finite()||offset<=200.*t||!near(station_of(mouth[1].1),wall_station,t){return None;}
    let mut result=None;
    for host in fold.neighbours(floor,true){
        if roles.iter().flatten().any(|id|*id==host)||host==a.host||
            !clean(g,host,floor)||g.nodes()[&host].tolerance>t{continue;}
        let Some(p)=plane(g,host)else{continue;};
        if !parallel(p.normal,axis)||!near(station_of(p.origin),wall_station,t){continue;}
        let Some(Connection::Inferred(bridges))=fold.connection(floor,host)else{continue;};
        if bridges.len()!=1||bridges[0].suppressed.len()!=1{continue;}
        let bridge=&bridges[0];let blend=bridge.suppressed[0];
        let verify=||->Option<ClosedEnd>{
            if !clean(g,blend,floor)||g.nodes()[&blend].tolerance>t{return None;}
            let (low,high,ids)=folded_contact_pair(b,g,fold,floor,host,f.origin,x,t,Concave)?;
            if ids.as_slice()!=[blend]{return None;}
            let rise=height(high[0].1);
            if !rise.is_finite()||rise<=200.*t||rise>=a.depth-200.*t{return None;}
            for i in 0..2{
                let p=plane(g,walls[i])?;
                if !near(station_of(low[i].1),station,t)||!near(station_of(high[i].1),wall_station,t)||
                    !near(height(low[i].1),0.,t)||!near(height(high[i].1),rise,t)||
                    [low[i].1,high[i].1].iter().any(|v|!near(dot(sub(*v,p.origin),p.normal),0.,t)){return None;}
            }
            let host_kind=match bridge.kind{
                TransitionKind::Chamfer=>{
                    let p=plane(g,blend)?;
                    if low.iter().chain(high.iter()).any(|v|!near(dot(sub(v.1,p.origin),p.normal),0.,t))||
                        dot(p.normal,x).abs()>1e-6||dot(p.normal,axis).abs()<=1e-6||
                        dot(p.normal,f.normal).abs()<=1e-6{return None;}
                    Concave
                }
                TransitionKind::Fillet=>{
                    let AnalyticSurface::Cylinder{origin,axis:ca,radius}=g.nodes()[&blend].analytic? else{return None;};
                    if !parallel(ca,x)||!near(radius,rise,t)||!near(radius,offset,t){return None;}
                    for i in 0..2{
                        let radial=|p:[f64;3]|{let d=sub(p,origin);let k=dot(d,ca);
                            std::array::from_fn(|j|d[j]-ca[j]*k)};
                        let l=radial(low[i].1);let h=radial(high[i].1);
                        if !near(norm(l),radius,t)||!near(norm(h),radius,t)||
                            !near(dot(l,f.normal)*sign,-radius,t)||!near(dot(h,axis)*outward,radius,t){return None;}
                    }
                    Smooth
                }
            };
            let edge_between=|left:TopologyId,right:TopologyId,vs:[TopologyId;2],kind:EdgeAdjacencyKind,curved:bool|->Option<TopologyId>{
                let es=g.shared_edges(left,right);
                if es.len()!=1||neighbour(g,left,es[0],kind)!=Some(right){return None;}
                let p=if curved{terminal_contact_points(b,g,es[0],left,x,t)?}else{edge_points(b,g,es[0],t)?};
                if vs[0]==vs[1]||!p.iter().any(|v|v.0==vs[0])||!p.iter().any(|v|v.0==vs[1]){return None;}
                Some(es[0])
            };
            let lower=edge_between(blend,floor,[low[0].0,low[1].0],host_kind,false)?;
            let upper=edge_between(blend,host,[high[0].0,high[1].0],host_kind,false)?;
            let mut side=[TopologyId(0);2];let mut corners=[TopologyId(0);2];
            for i in 0..2{
                side[i]=edge_between(blend,walls[i],[low[i].0,high[i].0],Concave,true)?;
                corners[i]=edge_between(host,walls[i],[high[i].0,mouth[i].0],Concave,false)?;
                // The blend must begin on the same physical side-floor
                // rail and terminate at the same physical side-end edge.
                let rails=g.shared_edges(floor,walls[i]);
                if rails.len()!=1||neighbour(g,floor,rails[0],Concave)!=Some(walls[i])||
                    !edge_points(b,g,rails[0],t)?.iter().any(|v|v.0==low[i].0){return None;}
                let top=g.shared_edges(walls[i],a.host);
                if top.len()!=1||neighbour(g,walls[i],top[0],Convex)!=Some(a.host)||
                    !edge_points(b,g,top[0],t)?.iter().any(|v|v.0==mouth[i].0){return None;}
            }
            let rim=edge_between(host,a.host,[mouth[0].0,mouth[1].0],Convex,false)?;
            let exact_outer=|id:TopologyId,edges:[TopologyId;4]|->bool{
                let Some(face)=g.face(b,id)else{return false;};
                if face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{return false;}
                let Some(w)=g.wire(b,face.wires[0])else{return false;};
                let set:BTreeSet<_>=edges.into_iter().collect();
                set.len()==4&&w.is_closed&&source_wire_cycle(b,g,&w.edges)&&
                    set==w.edges.iter().copied().collect()&&set==g.face_edges(id).iter().copied().collect()
            };
            if !exact_outer(blend,[lower,upper,side[0],side[1]])||
                !exact_outer(host,[upper,rim,corners[0],corners[1]]){return None;}
            Some(ClosedEnd{face:host,rim,transition:None,bottom_transition:Some(blend)})
        };
        if let Some(hit)=verify(){if result.replace(hit).is_some(){return None;}}
    }
    result
}

// Recover every physical mouth-side rim edge from its actual carrier.
// A split transition group must contribute one edge per member, with
// no ambiguous alternatives or repeated edges.
fn mouth_rim_edges(g:&BrepAag,wall:TopologyId,side:&MouthSide)->Option<Vec<TopologyId>>{
    let mut edges=Vec::new();
    if side.transitions.is_empty(){
        let es=g.shared_edges(wall,side.host);
        if es.len()!=1{return None;}
        edges.push(es[0]);
    }else{
        for &face in &side.transitions{
            let es=g.shared_edges(face,side.host);
            if es.len()!=1{return None;}
            edges.push(es[0]);
        }
    }
    Some(edges)
}

// Closed pocket entrance: actual mouth-side chains and the two end rims
// must exactly exhaust one physical inner wire. Never close with synthetic
// edges, positions alone or a union of separate inner wires.
fn folded_closed_mouth(b:&BRepTopology,g:&BrepAag,wall_a:TopologyId,wall_c:TopologyId,
    a:&MouthSide,c:&MouthSide,ends:[ClosedEnd;2])->bool{
    if a.host!=c.host||ends[0].face==ends[1].face{return false;}
    let Some(mut edges)=mouth_rim_edges(g,wall_a,a)else{return false;};
    let Some(other)=mouth_rim_edges(g,wall_c,c)else{return false;};
    edges.extend(other);edges.extend([ends[0].rim,ends[1].rim]);
    exact_inner(b,g,a.host,&edges)&&source_wire_cycle(b,g,&edges)
}

// A complete folded pocket is a single disk of owned source faces
// bounded exclusively by one real entrance wire on a separate host.
// Local contact witnesses alone are insufficient for instance promotion.
fn complete_folded_region(b:&BRepTopology,g:&BrepAag,owned:&BTreeSet<TopologyId>,
    host:TopologyId,rim:&[TopologyId])->bool{
    if owned.is_empty()||owned.len()>128||owned.contains(&host)||g.subgraph_components(owned).len()!=1{return false;}
    let wanted:BTreeSet<_>=rim.iter().copied().collect();
    if wanted.len()!=rim.len()||!exact_inner(b,g,host,rim)||!source_wire_cycle(b,g,rim){return false;}
    let mut edges=BTreeSet::new();let mut vertices=BTreeSet::new();let mut boundary=BTreeSet::new();
    for &id in owned{
        if !clean(g,id,host){return false;}
        let Some(face)=g.face(b,id)else{return false;};
        if face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{return false;}
        let Some(w)=g.wire(b,face.wires[0])else{return false;};
        let es:BTreeSet<_>=w.edges.iter().copied().collect();
        if !w.is_closed||es!=g.face_edges(id).iter().copied().collect()||
            !source_wire_cycle(b,g,&w.edges){return false;}
        for edge in es{
            let Some(e)=g.edge(b,edge)else{return false;};
            edges.insert(edge);vertices.extend(e.vertices.iter().copied());
            let fs=g.edge_faces(edge);
            if fs.len()!=2||!fs.contains(&id){return false;}
            let other=if fs[0]==id{fs[1]}else{fs[0]};
            if !owned.contains(&other){
                if other!=host{return false;}
                boundary.insert(edge);
            }
        }
    }
    boundary==wanted&&vertices.len()+owned.len()==edges.len()+1&&
        crate::topology::aag_fold::patch_vertex_fans(b,g,owned,&edges,&boundary)
}
fn folded_pocket_record(b:&BRepTopology,g:&BrepAag,fold:&crate::topology::aag_fold::FoldedAag,
    floor:TopologyId,walls:[TopologyId;2],a:&MouthSide,c:&MouthSide,ends:[ClosedEnd;2],
    bottom:&[TopologyId],width:f64,span:f64,depth:f64,index:usize)->Option<SupportingEvidenceRecord>{
    if a.host!=c.host||!folded_closed_mouth(b,g,walls[0],walls[1],a,c,ends){return None;}
    let mut rim=mouth_rim_edges(g,walls[0],a)?;
    rim.extend(mouth_rim_edges(g,walls[1],c)?);rim.extend(ends.map(|e|e.rim));rim.sort_unstable();
    let mut base=walls.to_vec();base.extend(ends.map(|e|e.face));
    let mut transitions=bottom.to_vec();transitions.extend(a.transitions.iter().copied());
    transitions.extend(c.transitions.iter().copied());
    for e in ends{transitions.extend([e.transition,e.bottom_transition].into_iter().flatten());}
    transitions.sort_unstable();
    if transitions.is_empty()||transitions.windows(2).any(|p|p[0]==p[1])||
        transitions.iter().any(|id|!fold.hidden().contains(id)){return None;}
    let mut parts=base.clone();parts.extend(transitions.iter().copied());parts.sort_unstable();
    if parts.windows(2).any(|p|p[0]==p[1])||parts.contains(&floor)||parts.contains(&a.host){return None;}
    let owned:BTreeSet<_>=std::iter::once(floor).chain(parts.iter().copied()).collect();
    if !complete_folded_region(b,g,&owned,a.host,&rim){return None;}
    let indices=|ids:&[TopologyId]|ids.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>();
    Some(SupportingEvidenceRecord{evidence_index:index,family_record_index:index,
        family:"native_folded_rectangular_pocket_candidate".into(),
        record:serde_json::json!({"width_mm":width,"common_length_mm":span,"depth_mm":depth,
            "wall_ids":base.iter().map(|id|id.0).collect::<Vec<_>>(),
            "transition_ids":transitions.iter().map(|id|id.0).collect::<Vec<_>>(),
            "mouth_edge_ids":rim.iter().map(|id|id.0).collect::<Vec<_>>(),
            "complete_owned_boundary":true,"automation_eligible":false,
            "scope":"closed geometric candidate; material side and process not certified"}),
        defining_face_indices:indices(&[floor])?,constituent_face_indices:indices(&parts)?,
        host_face_indices:indices(&[a.host])?,instance_face_group_indices:Vec::new(),
        defining_faces:vec![floor],constituent_faces:parts,host_faces:vec![a.host],instance_face_groups:Vec::new()})
}

// The folded graph supplies adjacency only. Physical contact edges on both
// hosts must still support the same straight longitudinal interval.
#[cfg(test)]
pub fn folded_candidates(b:&BRepTopology,g:&BrepAag,fold:&crate::topology::aag_fold::FoldedAag,scale:f64)
    ->Vec<crate::topology::topology_features::TopoGeomFeature>{
    folded_candidates_with_records(b,g,fold,scale,0).0
}
pub fn folded_candidates_with_records(b:&BRepTopology,g:&BrepAag,fold:&crate::topology::aag_fold::FoldedAag,scale:f64,offset:usize)
    ->(Vec<crate::topology::topology_features::TopoGeomFeature>,Vec<SupportingEvidenceRecord>){
    use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};
    use EdgeAdjacencyKind::Concave;
    if g.source()!=DihedralSource::Occt||!scale.is_finite()||scale<=0.{return (Vec::new(),Vec::new());}
    let mut records=Vec::new();
    // Bound pair enumeration. If incomplete, publish no partial inventory.
    let mut work=0usize;let mut out=Vec::new();
    for &floor in g.nodes().keys(){
        let Some(f)=plane(g,floor)else{continue;};
        if !fold.is_visible(floor)||!clean(g,floor,floor){continue;}
        let walls:Vec<_>=fold.neighbours(floor,true).into_iter().filter(|&id|
            clean(g,id,floor)&&plane(g,id).is_some_and(|p|dot(p.normal,f.normal).abs()<=1e-6)).collect();
        for (i,&a) in walls.iter().enumerate(){
            for &c in &walls[i+1..]{
                if work>=500_000{return (Vec::new(),Vec::new());}work+=1;
                let Some(pa)=plane(g,a)else{continue;};let Some(pc)=plane(g,c)else{continue;};
                if !parallel(pa.normal,pc.normal){continue;}
                let x=pa.normal;let Some(y)=unit(cross(f.normal,x))else{continue;};
                let x0=dot(sub(pa.origin,f.origin),x);let x1=dot(sub(pc.origin,f.origin),x);
                let width=(x1-x0).abs();
                let t=4.*[floor,a,c].into_iter().map(|id|g.nodes()[&id].tolerance).fold(1e-8_f64,f64::max);
                if !width.is_finite()||!t.is_finite()||width<=200.*t{continue;}
                // A supported wall connection returns its longitudinal interval,
                // source transition IDs and the sign of wall elevation.
                let support=|wall:TopologyId,wall_x:f64|->Option<([f64;2],Vec<TopologyId>,f64,f64,f64)>{
                    let (p,q,ids)=folded_contact_pair(b,g,fold,floor,wall,f.origin,y,t,Concave)?;
                    let mut span=p.map(|(_,p)|dot(sub(p,f.origin),y));span.sort_by(f64::total_cmp);
                    let mut ws=q.map(|(_,p)|dot(sub(p,f.origin),y));ws.sort_by(f64::total_cmp);
                    if span[1]-span[0]<=200.*t||!near(span[0],ws[0],t)||!near(span[1],ws[1],t){return None;}
                    let fx=dot(sub(p[0].1,f.origin),x);
                    if p.iter().any(|(_,p)|dot(sub(*p,f.origin),f.normal).abs()>t||
                        !near(dot(sub(*p,f.origin),x),fx,t))||
                        fx<x0.min(x1)-t||fx>x0.max(x1)+t||
                        q.iter().any(|(_,p)|!near(dot(sub(*p,f.origin),x),wall_x,t)){return None;}
                    if !ids.is_empty()&&(fx-wall_x).abs()<=t{return None;}
                    // All physical wall vertices must lie to one side of the
                    // supporting floor plane, not straddle it.
                    let mut lo=0_f64;let mut hi=0_f64;
                    for &edge in g.face_edges(wall){
                        let e=g.edge(b,edge)?;
                        for &id in &e.vertices{
                            let p=g.vertex(b,id)?.point.0;
                            let z=dot(sub(p,f.origin),f.normal);
                            if !z.is_finite(){return None;}lo=lo.min(z);hi=hi.max(z);
                        }
                    }
                    let sign=if lo>=-t&&hi>200.*t{1.}else if hi<=t&&lo< -200.*t{-1.}else{return None;};
                    if !ids.is_empty()&&q.iter().any(|(_,p)|dot(sub(*p,f.origin),f.normal)*sign<=t){return None;}
                    let bottom=dot(sub(q[0].1,f.origin),f.normal)*sign;
                    if !near(bottom,dot(sub(q[1].1,f.origin),f.normal)*sign,t){return None;}
                    Some((span,ids,sign,fx,bottom))
                };
                let Some((sa,ta_side,za,fa,ba))=support(a,x0)else{continue;};
                let Some((sc,tc,zc,fc,bc))=support(c,x1)else{continue;};
                // The two floor contacts must preserve the ordering of the
                // theoretical walls and leave a nondegenerate physical floor.
                if (fa-fc)*(x0-x1)<=0.||(fa-fc).abs()<=200.*t||za!=zc||!near(sa[0],sc[0],t)||!near(sa[1],sc[1],t){continue;}
                let bottom_blend=!ta_side.is_empty()||!tc.is_empty();
                // Avoid emitting a second hypothesis for ordinary sharp
                // recesses. Mouth-only folds are considered when one of
                // the walls has a certified virtual neighbour.
                let has_certified_virtual_neighbour = fold
                    .neighbours(floor, false)
                    .into_iter()
                    .chain([floor, a, c])
                    .any(|wall| {
                        fold.neighbours(wall, true).into_iter().any(|id| {
                            matches!(
                                fold.connection(wall, id),
                                Some(crate::topology::aag_fold::Connection::Inferred(_))
                            )
                        })
                    });
                if !bottom_blend && !has_certified_virtual_neighbour {
                    continue;
                }
                let mut ta=ta_side.clone();ta.extend(tc.iter().copied());ta.sort_unstable();ta.dedup();
                let w=width*scale;let len=(sa[1]-sa[0])*scale;
                if !w.is_finite()||!len.is_finite()||w<=0.||len<=0.{continue;}
                let mut related=vec![a,c];related.extend(ta.iter().copied());
                let ma=folded_mouth_side(b,g,fold,floor,a,f,x,y,x0,x1,sa,za,ba,&ta,t,&mut work);
                let mc=folded_mouth_side(b,g,fold,floor,c,f,x,y,x1,x0,sc,zc,bc,&ta,t,&mut work);
                if work>=500_000{return (Vec::new(),Vec::new());}
                let mut mouth_detail="槽口及深度未验证".to_string();
                let mut mouth_blend=false;
                if let (Some(ma),Some(mc))=(ma,mc){
                    let depth=ma.depth*scale;
                    if depth.is_finite()&&depth>0.&&near(ma.depth,mc.depth,t)&&
                        !ma.transitions.iter().any(|id|mc.transitions.contains(id)){
                        let roles=[ma.transitions.clone(),vec![a],ta_side.clone(),vec![floor],tc.clone(),vec![c],mc.transitions.clone()];
                        let mut ends=[None;2];let mut closed=[None;2];
                        let mut extended=[false;2];
                        for end in 0..2{
                            extended[end]=[ma.host_ends[end],mc.host_ends[end]].iter()
                                .any(|v|!near(dot(sub(v.1,f.origin),y),sa[end],t));
                            if !extended[end]{
                                ends[end]=folded_open_end(b,g,floor,&roles,&ma,&mc,f.origin,y,end,sa[end],t);
                            }
                            if ends[end].is_none(){
                                closed[end]=folded_closed_end(b,g,fold,floor,&roles,&ma,&mc,f,y,za,end,sa[end],t);
                                if closed[end].is_none()&&extended[end]{
                                    closed[end]=folded_bottom_end(b,g,fold,floor,&roles,&ma,&mc,f,y,za,end,sa[end],t);
                                }
                            }
                        }
                        if ends[0].is_some()&&ends[0]==ends[1]{ends=[None;2];}
                        if matches!((closed[0],closed[1]),(Some(a),Some(c)) if a.face==c.face||
                            a.transition.is_some()&&a.transition==c.transition||
                            a.bottom_transition.is_some()&&a.bottom_transition==c.bottom_transition){closed=[None;2];}
                        // A widened longitudinal rim is not a verified
                        // mouth unless each extension has its own end blend.
                        if (0..2).all(|i|!extended[i]||closed[i].is_some_and(|e|e.transition.is_some()||e.bottom_transition.is_some())){
                            mouth_blend=!ma.transitions.is_empty()||!mc.transitions.is_empty()||
                                closed.iter().flatten().any(|e|e.transition.is_some()||e.bottom_transition.is_some());
                            let extra:BTreeSet<_>=[ma.host,mc.host].into_iter().chain(ma.transitions.iter().copied())
                                .chain(mc.transitions.iter().copied()).collect();
                            related.extend(extra.into_iter().filter(|id|*id!=floor&&*id!=a&&*id!=c&&!ta.contains(id)));
                            mouth_detail=format!("双侧直段槽口共面，局部支撑深度 {:.6} mm，槽口过渡面 {} 个",depth,ma.transitions.len()+mc.transitions.len());
                            let end_faces:BTreeSet<_>=ends.into_iter().flatten().collect();
                            mouth_detail.push_str(&format!("；真实开放端外环接触链验证 {}/2",end_faces.len()));
                            for id in end_faces{if !related.contains(&id){related.push(id);}}
                            let closed_count=closed.iter().flatten().count();
                            if closed_count>0{
                                mouth_detail.push_str(&format!("；真实封闭端壁验证 {}/2",closed_count));
                                for v in closed.iter().flatten(){
                                    if !related.contains(&v.face){related.push(v.face);}
                                    for id in [v.transition,v.bottom_transition].into_iter().flatten(){if !related.contains(&id){related.push(id);}}
                                }
                            }
                            let bottom_ends=closed.iter().flatten().filter_map(|e|e.bottom_transition).count();
                            if bottom_ends>0{mouth_detail.push_str(&format!("；端壁底部过渡面验证 {}/2",bottom_ends));}
                            let end_blends=closed.iter().flatten().filter(|e|e.transition.is_some()).count();
                            if end_blends>0{
                                let fillets=closed.iter().flatten().filter_map(|e|e.transition)
                                    .filter(|id|matches!(g.nodes()[id].analytic,Some(AnalyticSurface::Cylinder{..}))).count();
                                if end_blends>fillets{mouth_detail.push_str(&format!("；端壁槽口倒角验证 {}/2",end_blends-fillets));}
                                if fillets>0{mouth_detail.push_str(&format!("；端壁槽口圆角验证 {}/2",fillets));}
                            }
                            if let [Some(e0),Some(e1)]=closed{
                                if folded_closed_mouth(b,g,a,c,&ma,&mc,[e0,e1]){
                                    mouth_detail.push_str("；同一入口面完整真实内环已验证");
                                    if let Some(r)=folded_pocket_record(b,g,fold,floor,[a,c],&ma,&mc,[e0,e1],&ta,w,len,depth,offset+records.len()){
                                        records.push(r);
                                    }
                                }
                            }
                        }
                    }
                }
                if !bottom_blend&&!mouth_blend{continue;}
                out.push(TopoGeomFeature{kind:TopoGeomFeatureKind::ParallelWallRecessCandidate,entity_id:floor,
                    entity_kind:"Face",related_entity_ids:related,
                    detail:format!("虚拟折叠 AAG 凹区边界候选：底部过渡面 {} 个；理论壁间距 {:.6} mm，实际接触公共直段 {:.6} mm；{}；圆角凹凸、未验证端部及完整入口不作推断，不用于自动标注",ta.len(),w,len,mouth_detail)});
                if out.len()>20_000{return (Vec::new(),Vec::new());}
            }
        }
    }
    (out,records)
}


// Narrow keyseat hypothesis: two straight parallel wall trims meet the
// same cylindrical carrier along axial generators. Never infer shaft
// material direction or key fit from a cylinder carrier alone.
fn keyseat(b:&BRepTopology,g:&BrepAag,c:&RecessFloorCandidate)->Option<(TopologyId,[TopologyId;2],f64,f64)>{
    use EdgeAdjacencyKind::{Concave,Convex};
    if !c.width.is_finite()||!c.common_length.is_finite()||c.width<=0.||c.common_length<=0.{return None;}
    if c.walls[0]==c.walls[1]||c.walls.contains(&c.floor)||c.rims[0]==c.rims[1]{return None;}
    let f=plane(g,c.floor)?;let a=plane(g,c.walls[0])?;let d=plane(g,c.walls[1])?;
    if !parallel(a.normal,d.normal)||dot(a.normal,f.normal).abs()>1e-6{return None;}
    let x=a.normal;let y=unit(cross(f.normal,x))?;
    let mut t=1e-8_f64;
    for id in [c.floor,c.walls[0],c.walls[1]]{
        if !clean(g,id,c.floor){return None;}
        t=t.max(g.nodes()[&id].tolerance);
        for &e in g.face_edges(id){
            let edge=g.edge(b,e)?;
            if !edge.tolerance.is_finite()||edge.tolerance<0.{return None;}t=t.max(edge.tolerance);
            for &v in &edge.vertices{let tol=g.vertex(b,v)?.tolerance;if !tol.is_finite()||tol<0.{return None;}t=t.max(tol);}
        }
    }
    t*=4.;
    if !t.is_finite()||c.width.min(c.common_length)<=200.*t{return None;}
    let mut top=[TopologyId(0);2];let mut host=None;let mut z=None;let mut depth=0.;
    let mut span=[0.;2];
    for i in 0..2{
        let w=c.walls[i];
        if neighbour(g,c.floor,c.rims[i],Concave)!=Some(w){return None;}
        let r=rectangle(b,g,w,f.origin,[y,f.normal],t)?;
        let (sign,low,high)=if near(r.bounds[1][0],0.,t)&&r.bounds[1][1]>200.*t{(1.,2,3)}
            else if near(r.bounds[1][1],0.,t)&&r.bounds[1][0]< -200.*t{(-1.,3,2)}else{return None;};
        if r.edges[low]!=c.rims[i]||!near(r.bounds[0][1]-r.bounds[0][0],c.common_length,t){return None;}
        let height=r.bounds[1][1]-r.bounds[1][0];
        if i==0{span=r.bounds[0];depth=height;z=Some(sign);}
        else if z!=Some(sign)||!near(depth,height,t)||!near(span[0],r.bounds[0][0],t)||!near(span[1],r.bounds[0][1],t){return None;}
        let h=neighbour(g,w,r.edges[high],Convex)?;
        if host.is_some_and(|old|old!=h){return None;}
        host=Some(h);top[i]=r.edges[high];
    }
    let host=host?;
    let h=g.nodes().get(&host)?;let base=g.nodes().get(&c.floor)?;
    if !h.closed_solid||h.solids!=base.solids||h.shells!=base.shells||h.tolerance>t||
        !h.tolerance.is_finite()||h.tolerance<0.||g.face_edges(host).iter().any(|e|
            !matches!(g.edges()[e].topology,EdgeTopology::Manifold|EdgeTopology::Seam)){return None;}
    let AnalyticSurface::Cylinder{origin,axis,radius}=h.analytic? else{return None;};
    if !parallel(axis,y)||!radius.is_finite()||radius<=200.*t{return None;}
    let sign=z?;
    // A centered keyseat has symmetric generators about its radial plane.
    // Reject eccentric, internal or straddling configurations where possible;
    // the carrier orientation/material side remains explicitly unverified.
    let mut xs=[0.;2];
    let floor_height=dot(sub(f.origin,origin),f.normal)*sign;
    if !floor_height.is_finite()||floor_height<=t{return None;}
    for i in 0..2{
        let p=edge_points(b,g,top[i],t)?;
        let mut s=p.map(|(_,p)|dot(sub(p,f.origin),y));s.sort_by(f64::total_cmp);
        if !near(s[0],span[0],t)||!near(s[1],span[1],t){return None;}
        xs[i]=dot(sub(p[0].1,origin),x);
        for (_,pt) in p{
            let v=sub(pt,origin);
            if !near(norm(cross(v,axis)),radius,t)||!near(dot(v,x),xs[i],t)||
                !near(dot(v,f.normal)*sign,floor_height+depth,t){return None;}
        }
    }
    if !near(xs[0]+xs[1],0.,t)||!near((xs[1]-xs[0]).abs(),c.width,t)||
        floor_height+depth>radius+t{return None;}
    Some((host,top,radius,depth))
}

// Verify a flat axial end cap independently. A curved or split end is
// deliberately unresolved. An end cap must connect the two side walls,
// the floor and the cylindrical host by four distinct physical edges.
fn keyseat_flat_ends(b:&BRepTopology,g:&BrepAag,c:&RecessFloorCandidate,host:TopologyId,
    top:[TopologyId;2])->Vec<TopologyId>{
    use EdgeAdjacencyKind::{Concave,Convex};
    let check=||->Option<Vec<TopologyId>>{
        let f=plane(g,c.floor)?;let a=plane(g,c.walls[0])?;
        let y=unit(cross(f.normal,a.normal))?;
        let AnalyticSurface::Cylinder{origin,axis,radius}=g.nodes().get(&host)?.analytic? else{return None;};
        let mut t=1e-8_f64;
        for id in [c.floor,c.walls[0],c.walls[1],host]{
            let n=g.nodes().get(&id)?;
            if !n.tolerance.is_finite()||n.tolerance<0.{return None;}t=t.max(n.tolerance);
            if id==host{continue;}
            for &e in g.face_edges(id){
                let edge=g.edge(b,e)?;
                if !edge.tolerance.is_finite()||edge.tolerance<0.{return None;}t=t.max(edge.tolerance);
                for &v in &edge.vertices{let tol=g.vertex(b,v)?.tolerance;if !tol.is_finite()||tol<0.{return None;}t=t.max(tol);}
            }
        }
        t*=4.;
        if !t.is_finite()||c.width.min(c.common_length)<=200.*t{return None;}
        let floor=rectangle(b,g,c.floor,f.origin,[a.normal,y],t)?;
        if floor.edges[..2].iter().copied().collect::<BTreeSet<_>>()!=c.rims.into_iter().collect(){return None;}
        let mut out=Vec::new();
        for e in 0..2{
            let rim=floor.edges[2+e];
            let Some(end)=neighbour(g,c.floor,rim,Concave)else{continue;};
            let Some(p)=plane(g,end)else{continue;};
            if !clean(g,end,c.floor)||g.nodes()[&end].tolerance>t||!parallel(p.normal,y)||
                !near(dot(sub(p.origin,f.origin),y),floor.bounds[1][e],t){continue;}
            let Some(face)=g.face(b,end)else{continue;};
            if face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{continue;}
            let Some(w)=g.wire(b,face.wires[0])else{continue;};
            let es:BTreeSet<_>=w.edges.iter().copied().collect();
            if !w.is_closed||w.edges.len()!=4||es.len()!=4||
                es!=g.face_edges(end).iter().copied().collect()||!es.contains(&rim){continue;}
            let mut corners=Vec::new();let mut lower=Vec::new();let mut upper=Vec::new();
            let mut valid=true;
            for i in 0..2{
                let r=g.shared_edges(end,c.walls[i]);
                if r.len()!=1||!es.contains(&r[0])||neighbour(g,end,r[0],Concave)!=Some(c.walls[i]){
                    valid=false;break;
                }
                let Some(pts)=edge_points(b,g,r[0],t)else{valid=false;break;};
                let Some(bot)=edge_points(b,g,c.rims[i],t)else{valid=false;break;};
                let Some(mouth)=edge_points(b,g,top[i],t)else{valid=false;break;};
                let Some(l)=pts.iter().find(|p|bot.iter().any(|q|p.0==q.0))else{valid=false;break;};
                let Some(u)=pts.iter().find(|p|mouth.iter().any(|q|p.0==q.0))else{valid=false;break;};
                if l.0==u.0||pts.iter().any(|(_,pt)|!near(dot(sub(*pt,f.origin),y),floor.bounds[1][e],t)){
                    valid=false;break;
                }
                lower.push(l.0);upper.push(u.0);corners.push(r[0]);
            }
            if !valid||corners.len()!=2||corners[0]==corners[1]{continue;}
            let Some(bottom)=edge_points(b,g,rim,t)else{continue;};
            if bottom.iter().map(|p|p.0).collect::<BTreeSet<_>>()!=lower.into_iter().collect(){continue;}
            let Some(mouth)=es.iter().copied().find(|id|*id!=rim&&!corners.contains(id))else{continue;};
            if neighbour(g,end,mouth,Convex)!=Some(host){continue;}
            let Some(arc)=g.edge(b,mouth)else{continue;};
            let CurveGeometry::Circle{center,axis:ca,radius:cr, ..}=&arc.curve else{continue;};
            let Some(ca)=unit(ca.0)else{continue;};
            if !parallel(ca,axis)||!near(*cr,radius,t)||norm(cross(sub(center.0,origin),axis))>t||
                !near(dot(sub(center.0,f.origin),y),floor.bounds[1][e],t)||
                arc.is_closed||arc.vertices.len()!=2||arc.vertices.iter().copied().collect::<BTreeSet<_>>()!=upper.into_iter().collect()||
                !arc.tolerance.is_finite()||arc.tolerance<0.||arc.tolerance>t{continue;}
            // Carrier and angular magnitude agree. CAD-IR still lacks the
            // oriented arc frame: do not claim which of the two sweeps is used.
            let expected=2.*(c.width/(2.*radius)).clamp(0.,1.).asin();
            if !near(arc.range.end-arc.range.start,expected,1e-6){continue;}
            out.push(end);
        }
        out.sort_unstable();out.dedup();Some(out)
    };
    check().unwrap_or_default()
}

fn keyseat_candidates(b:&BRepTopology,g:&BrepAag,seeds:&[RecessFloorCandidate],scale:f64,offset:usize)->Vec<SupportingEvidenceRecord>{
    let mut out=Vec::new();let mut seen=BTreeSet::new();
    for c in seeds{
        let Some((host,top,radius,depth))=keyseat(b,g,c)else{continue;};
        let mut walls=c.walls;walls.sort_unstable();
        if !seen.insert((c.floor,walls,host)){continue;}
        let ends=keyseat_flat_ends(b,g,c,host,top);
        let dims=[c.width*scale,c.common_length*scale,radius*scale,depth*scale];
        if dims.iter().any(|x|!x.is_finite()||*x<=0.){continue;}
        let Some(d)=g.face_index(c.floor)else{continue;};let Some(h)=g.face_index(host)else{continue;};
        let Some(p)=walls.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()else{continue;};
        out.push(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:out.len(),
            family:"native_axial_keyseat_candidate".into(),record:serde_json::json!({
                "backend":"OCCT/CAD-IR","width_mm":dims[0],"straight_length_mm":dims[1],
                "host_radius_mm":dims[2],"wall_height_mm":dims[3],
                "mouth_rim_ids":top.map(|id|id.0),"floor_rim_ids":c.rims.map(|id|id.0),
                "external_material_verified":false,"end_shape_verified":false,
                "flat_end_contact_face_ids":ends.iter().map(|id|id.0).collect::<Vec<_>>(),"flat_end_contact_count":ends.len(),
                "scope":"centered axial recess on a shared cylindrical carrier; flat end contacts may be verified independently; oriented arc sweep, external material side and keyway function not established"}),
            defining_face_indices:vec![d],constituent_face_indices:p,host_face_indices:vec![h],
            instance_face_group_indices:Vec::new(),defining_faces:vec![c.floor],constituent_faces:walls.to_vec(),
            host_faces:vec![host],instance_face_groups:Vec::new()});
    }
    out
}


/// Enrich only with independently mapped OCCT evidence for the exact host
/// face. In particular, a coaxial neighbouring shaft is not sufficient.
/// Interrupted cylindrical faces may have no native segment record.
pub fn reconcile_keyseat_hosts(g:&BrepAag,records:&mut Vec<SupportingEvidenceRecord>,
    native:&[SupportingEvidenceRecord],offset:usize){
    records.retain_mut(|r|{
        if r.family!="native_axial_keyseat_candidate"{return true;}
        let [host]=r.host_faces.as_slice()else{return false;};
        let Some(index)=g.face_index(*host)else{return false;};
        if r.host_face_indices.as_slice()!=[index]{return false;}
        let mut external=false;let mut internal=false;
        let Some(radius)=r.record["host_radius_mm"].as_f64()else{return false;};
        for n in native{
            if n.defining_faces.as_slice()!=[*host]||n.defining_face_indices.as_slice()!=[index]||
                n.record["backend"].as_str()!=Some("OCCT"){continue;}
            if !matches!(n.family.as_str(),"native_bore_wall"|"native_shaft_wall"){continue;}
            let (Some(diameter),Some(tol))=(n.record["diameter_mm"].as_f64(),n.record["tolerance_mm"].as_f64())else{continue;};
            if !tol.is_finite()||tol<=0.||tol>=radius*0.005||!near(diameter*0.5,radius,tol*4.){continue;}
            if n.family=="native_bore_wall"{internal=true;}else{external=true;}
        }
        // A positively identified bore or a conflicting material classification
        // is not an external keyseat. Missing evidence is not a rejection.
        if internal{return false;}
        if external{
            r.record["external_material_verified"]=serde_json::Value::Bool(true);
            r.record["host_material_source"]=serde_json::Value::String("OCCT_same_source_face".into());
            r.record["scope"]=serde_json::Value::String("centered axial recess on independently classified external cylindrical host; full end geometry and keyway function remain unresolved".into());
        }
        true
    });
    let mut keyseat_count=0;
    for (i,r) in records.iter_mut().enumerate(){
        r.evidence_index=offset+i;
        if r.family=="native_axial_keyseat_candidate"{r.family_record_index=keyseat_count;keyseat_count+=1;}
    }
}

fn same(a:&Verified,b:&Verified)->bool{
    a.kind==b.kind&&a.floor==b.floor&&a.walls==b.walls&&a.hosts==b.hosts&&
        a.floor_rims==b.floor_rims&&a.top_rims==b.top_rims&&
        [a.width,a.length,a.depth].iter().zip([b.width,b.length,b.depth]).all(|(&x,y)|(x-y).abs()<=x.abs().max(y.abs())*1e-8)
}
// Full-width open step: one rectangular riser, one concave and one
// convex terrace contact, and two real common exterior end caps.
fn open_step_records(b:&BRepTopology,g:&BrepAag,scale:f64,offset:usize)->Vec<SupportingEvidenceRecord>{
    use EdgeAdjacencyKind::{Concave,Convex};
    let mut out=Vec::new();
    for &riser in g.nodes().keys(){
        let inspect=||->Option<SupportingEvidenceRecord>{
            let p=plane(g,riser)?;
            if !clean(g,riser,riser)||g.face_edges(riser).len()!=4{return None;}
            let t=4.*g.nodes()[&riser].tolerance.max(1e-8);
            let mut low=None;
            for &e in g.face_edges(riser){
                if let Some(f)=neighbour(g,riser,e,Concave){
                    if low.replace((e,f)).is_some(){return None;}
                }
            }
            let (edge,lower)=low?;
            let f=plane(g,lower)?;
            if !clean(g,lower,riser)||dot(p.normal,f.normal).abs()>1e-6{return None;}
            let [(_,a),(_,c)]=edge_points(b,g,edge,t)?;
            let x=unit(sub(c,a))?;
            if dot(x,f.normal).abs()>1e-6{return None;}
            let r=rectangle(b,g,riser,a,[x,f.normal],t)?;
            let slot=if r.edges[2]==edge{0}else if r.edges[3]==edge{1}else{return None;};
            let z=if slot==0{f.normal}else{f.normal.map(|v|-v)};
            let r=rectangle(b,g,riser,a,[x,z],t)?;
            let height=r.bounds[1][1]-r.bounds[1][0];
            let span=norm(sub(c,a));
            if !near(r.bounds[0][0],0.,t)||!near(r.bounds[0][1],span,t)||!near(r.bounds[1][0],0.,t)||r.edges[2]!=edge{return None;}
            let upper=neighbour(g,riser,r.edges[3],Convex)?;
            let u=plane(g,upper)?;
            if !clean(g,upper,riser)||!parallel(u.normal,z)||!near(dot(sub(u.origin,a),z),height,t){return None;}
            let ends=[neighbour(g,riser,r.edges[0],Convex)?,neighbour(g,riser,r.edges[1],Convex)?];
            if BTreeSet::from([riser,lower,upper,ends[0],ends[1]]).len()!=5{return None;}
            let mut terraces=Vec::new();let mut sides=Vec::new();
            for (face,join) in [(lower,edge),(upper,r.edges[3])]{
                let rect=rectangle(b,g,face,a,[x,p.normal],t)?;
                if !near(rect.bounds[0][0],0.,t)||!near(rect.bounds[0][1],span,t){return None;}
                let side=if rect.edges[2]==join{0}else if rect.edges[3]==join{1}else{return None;};
                let free=rect.edges[3-side];
                let outer=neighbour(g,face,free,Convex)?;
                if !clean(g,outer,riser)||!parallel(plane(g,outer)?.normal,p.normal){return None;}
                for i in 0..2{
                    if neighbour(g,face,rect.edges[i],Convex)!=Some(ends[i])||
                        !wire_contains(b,g,ends[i],rect.edges[i],WireRole::Outer){return None;}
                }
                if !near(rect.bounds[1][side],0.,t){return None;}
                let width=rect.bounds[1][1]-rect.bounds[1][0];
                terraces.push((width,rect.bounds[1][1-side]));
                sides.push(outer);
            }
            if terraces[0].1*terraces[1].1>=0.||sides[0]==sides[1]||sides.iter().any(|id|[riser,lower,upper,ends[0],ends[1]].contains(id)){return None;}
            // Both side exteriors must terminate at a single bottom plane.
            // This excludes the neighboring wall of a groove or a rib.
            let mut base=None;
            for i in 0..2{
                let side=sides[i];let rect=rectangle(b,g,side,a,[x,z],t)?;
                let level=if i==0{0.}else{height};
                if !near(rect.bounds[0][0],0.,t)||!near(rect.bounds[0][1],span,t)||
                    !near(rect.bounds[1][1],level,t)||rect.bounds[1][0]>= -200.*t{return None;}
                if neighbour(g,side,rect.edges[3],Convex)!=Some(if i==0{lower}else{upper}){return None;}
                for j in 0..2{if neighbour(g,side,rect.edges[j],Convex)!=Some(ends[j]){return None;}}
                let bottom=neighbour(g,side,rect.edges[2],Convex)?;
                if base.is_some_and(|old|old!=bottom)||!parallel(plane(g,bottom)?.normal,z){return None;}
                base=Some(bottom);
            }
            let base=base?;
            let br=rectangle(b,g,base,a,[x,p.normal],t)?;
            if !near(br.bounds[0][0],0.,t)||!near(br.bounds[0][1],span,t)||
                !near(br.bounds[1][0],terraces[0].1.min(terraces[1].1),t)||
                !near(br.bounds[1][1],terraces[0].1.max(terraces[1].1),t){return None;}
            for i in 0..2{if neighbour(g,base,br.edges[i],Convex)!=Some(ends[i]){return None;}}
            let all=BTreeSet::from([riser,lower,upper,sides[0],sides[1],base,ends[0],ends[1]]);
            if all.len()!=8{return None;}
            for id in all.iter().copied(){
                if !clean(g,id,riser)||g.neighbours()[&id].keys().any(|other|!all.contains(other)){return None;}
                let face=g.face(b,id)?;
                if face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{return None;}
                let w=g.wire(b,face.wires[0])?;
                if !w.is_closed||!source_wire_cycle(b,g,&w.edges){return None;}
            }
            for (i,end) in ends.into_iter().enumerate(){
                let ep=plane(g,end)?;
                if !parallel(ep.normal,x)||!near(dot(sub(ep.origin,a),x),if i==0{0.}else{span},t)||
                    g.face_edges(end).len()!=6||g.neighbours()[&end].len()!=6||
                    g.neighbours()[&end].keys().any(|id|g.pair_kind(end,*id)!=Convex){return None;}
                let face=g.face(b,end)?;let wire=g.wire(b,face.wires[0])?;
                if wire.edges.len()!=6||wire.edges.iter().copied().collect::<BTreeSet<_>>()!=g.face_edges(end).iter().copied().collect(){return None;}
                let mut remaining:BTreeSet<_>=wire.edges.iter().copied().collect();
                let first=*remaining.iter().next()?;
                let [(_,start),(next,_)]=edge_points(b,g,first,t)?;
                let mut cur=next;let mut pts=vec![start];remaining.remove(&first);
                while !remaining.is_empty(){
                    let mut found=None;
                    for &edge in &remaining{
                        let p=edge_points(b,g,edge,t)?;
                        if let Some(j)=p.iter().position(|v|v.0==cur){
                            if found.replace((edge,p[j].1,p[1-j].0)).is_some(){return None;}
                        }
                    }
                    let (edge,pt,next)=found?;pts.push(pt);cur=next;remaining.remove(&edge);
                }
                if pts.iter().any(|pt|!near(dot(sub(*pt,ep.origin),ep.normal),0.,t)){return None;}
                let chart:Vec<_>=pts.iter().map(|pt|{let d=sub(*pt,a);[dot(d,p.normal),dot(d,z)]}).collect();
                if !crate::topology::aag_fold::simple_polygon(&chart,t){return None;}
            }
            let hosts=vec![upper,ends[0],ends[1]];
            let dims=[terraces[0].0*scale,span*scale,height*scale];
            if dims.iter().any(|x|!x.is_finite()||*x<=0.){return None;}
            Some(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:out.len(),
                family:"native_open_step_candidate".into(),record:serde_json::json!({
                    "width_mm":dims[0],"span_mm":dims[1],"height_mm":dims[2],
                    "end_cap_ids":ends.map(|id|id.0),"automation_eligible":false,
                    "scope":"full-width prismatic step; datum interpretation provisional"}),
                defining_face_indices:vec![g.face_index(riser)?],constituent_face_indices:vec![g.face_index(lower)?],
                host_face_indices:hosts.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()?,
                instance_face_group_indices:Vec::new(),defining_faces:vec![riser],constituent_faces:vec![lower],
                host_faces:hosts,instance_face_groups:Vec::new()})
        };
        if let Some(r)=inspect(){out.push(r);}
    }
    out
}

// Full-span sharp rib: two concave shoulders, two convex crest
// corners, and an eight-sided orthogonal source section. Verify every
// strip and both caps rather than guessing a rib from aspect ratio.
fn straight_rib_records(b:&BRepTopology,g:&BrepAag,scale:f64,offset:usize)->Vec<SupportingEvidenceRecord>{
    use EdgeAdjacencyKind::{Concave,Convex};
    let mut out=Vec::new();
    for &cap in g.nodes().keys(){
        let inspect=||->Option<SupportingEvidenceRecord>{
            let f=plane(g,cap)?;
            if !clean(g,cap,cap)||g.face_edges(cap).len()!=8{return None;}
            let face=g.face(b,cap)?;
            if face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{return None;}
            let w=g.wire(b,face.wires[0])?;
            if !w.is_closed||w.edges.len()!=8||w.edges.iter().copied().collect::<BTreeSet<_>>()!=
                g.face_edges(cap).iter().copied().collect(){return None;}
            let t=4.*g.nodes()[&cap].tolerance.max(1e-8);
            let mut adj=BTreeMap::<TopologyId,Vec<(TopologyId,TopologyId)>>::new();
            let mut points=BTreeMap::new();
            for &edge in &w.edges{
                let [(a,p),(c,q)]=edge_points(b,g,edge,t)?;
                let e=g.edge(b,edge)?;
                if !near(norm(sub(p,q)),e.range.end-e.range.start,t)||
                    !near(dot(sub(p,f.origin),f.normal),0.,t)||!near(dot(sub(q,f.origin),f.normal),0.,t){return None;}
                adj.entry(a).or_default().push((c,edge));adj.entry(c).or_default().push((a,edge));
                points.insert(a,p);points.insert(c,q);
            }
            if adj.len()!=8||adj.values().any(|v|v.len()!=2){return None;}
            let start=*adj.keys().next()?;let mut cur=start;let mut prev=None;let mut seen=BTreeSet::new();
            let mut verts=Vec::new();let mut rim=Vec::new();
            for _ in 0..8{
                if !seen.insert(cur){return None;}
                verts.push(points[&cur]);
                let &(next,e)=adj[&cur].iter().find(|(id,_)|Some(*id)!=prev)?;
                rim.push(e);prev=Some(cur);cur=next;
            }
            if cur!=start{return None;}
            let dirs=(0..8).map(|i|unit(sub(verts[(i+1)%8],verts[i]))).collect::<Option<Vec<_>>>()?;
            if (0..8).any(|i|dot(dirs[i],dirs[(i+1)%8]).abs()>1e-6){return None;}
            let x=dirs[0];let y=cross(f.normal,x);
            let chart:Vec<_>=verts.iter().map(|p|{let d=sub(*p,verts[0]);[dot(d,x),dot(d,y)]}).collect();
            if !crate::topology::aag_fold::simple_polygon(&chart,t){return None;}
            let area=(0..8).map(|i|chart[i][0]*chart[(i+1)%8][1]-chart[i][1]*chart[(i+1)%8][0]).sum::<f64>();
            if !area.is_finite()||area.abs()<=200.*t*t{return None;}
            let reflex:Vec<_>=(0..8).map(|i|dot(cross(dirs[(i+7)%8],dirs[i]),f.normal)*area.signum()<0.).collect();
            if reflex.iter().filter(|&&v|v).count()!=2{return None;}
            let c=(0..8).find(|&i|reflex[i]&&reflex[(i+3)%8])?;
            let at=|i:usize|(c+i)%8;
            let length=|i:usize|norm(sub(verts[(i+1)%8],verts[i]));
            let height=length(c);let width=length(at(1));
            if !height.is_finite()||!width.is_finite()||height<=200.*t||width<=200.*t{return None;}
            // Both shoulders lie on the same level, flank the crest on
            // opposite sides, and the base lies below them.
            if !near(height,length(at(2)),t)||dot(dirs[c],dirs[at(2)])> -1.+1e-6||
                dot(dirs[at(7)],dirs[at(1)])<1.-1e-6||dot(dirs[at(3)],dirs[at(1)])<1.-1e-6||
                dot(sub(verts[at(5)],verts[c]),dirs[c])>= -200.*t{return None;}
            let walls=rim.iter().map(|&id|neighbour(g,cap,id,Convex)).collect::<Option<Vec<_>>>()?;
            if walls.iter().copied().collect::<BTreeSet<_>>().len()!=8{return None;}
            let first=rectangle(b,g,walls[0],verts[0],[dirs[0],f.normal],t)?;
            let z=if near(first.bounds[1][0],0.,t)&&first.bounds[1][1]>200.*t{f.normal}
                else if near(first.bounds[1][1],0.,t)&&first.bounds[1][0]< -200.*t{f.normal.map(|v|-v)}else{return None;};
            let span=first.bounds[1][1]-first.bounds[1][0];
            let mut opposite=None;let mut far_edges=Vec::new();
            for i in 0..8{
                let wall=walls[i];if !clean(g,wall,cap){return None;}
                let r=rectangle(b,g,wall,verts[i],[dirs[i],z],t)?;
                let kind=|j:usize|if reflex[j]{Concave}else{Convex};
                if !near(r.bounds[0][0],0.,t)||!near(r.bounds[0][1],length(i),t)||
                    !near(r.bounds[1][0],0.,t)||!near(r.bounds[1][1],span,t)||r.edges[2]!=rim[i]||
                    neighbour(g,wall,r.edges[0],kind(i))!=Some(walls[(i+7)%8])||
                    neighbour(g,wall,r.edges[1],kind((i+1)%8))!=Some(walls[(i+1)%8]){return None;}
                let other=neighbour(g,wall,r.edges[3],Convex)?;
                if opposite.is_some_and(|old|old!=other)||walls.contains(&other)||other==cap{return None;}
                opposite=Some(other);far_edges.push(r.edges[3]);
            }
            let other=opposite?;
            if cap>=other||!clean(g,other,cap){return None;}
            let op=plane(g,other)?;
            if !parallel(op.normal,z)||!near(dot(sub(op.origin,f.origin),z),span,t){return None;}
            let face=g.face(b,other)?;
            if face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{return None;}
            let w=g.wire(b,face.wires[0])?;
            if !w.is_closed||w.edges.len()!=8||far_edges.iter().copied().collect::<BTreeSet<_>>()!=
                w.edges.iter().copied().collect()||!source_wire_cycle(b,g,&w.edges){return None;}
            for &edge in &w.edges{
                if edge_points(b,g,edge,t)?.iter().any(|v|!near(dot(sub(v.1,op.origin),op.normal),0.,t)){return None;}
            }
            let def=walls[at(1)];let parts=vec![walls[c],walls[at(2)]];
            let hosts=vec![walls[at(7)],walls[at(3)],cap,other];
            let dims=[width*scale,span*scale,height*scale];
            if dims.iter().any(|v|!v.is_finite()||*v<=0.){return None;}
            Some(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:out.len(),
                family:"native_straight_rib_candidate".into(),record:serde_json::json!({
                    "width_mm":dims[0],"span_mm":dims[1],"height_mm":dims[2],
                    "end_cap_ids":[cap.0,other.0],"automation_eligible":false,
                    "scope":"full-span sharp raised strip; rib function and manufacturing intent not inferred"}),
                defining_face_indices:vec![g.face_index(def)?],
                constituent_face_indices:parts.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()?,
                host_face_indices:hosts.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>()?,
                instance_face_group_indices:Vec::new(),defining_faces:vec![def],constituent_faces:parts,
                host_faces:hosts,instance_face_groups:Vec::new()})
        };
        if let Some(r)=inspect(){out.push(r);}
    }
    out
}

// Full orthogonal prism evidence, shared by multilevel section rules.
// Native labels are checked against winding on every longitudinal seam.
struct OrthogonalPrism{
    verts:Vec<[f64;3]>,dirs:Vec<[f64;3]>,walls:Vec<TopologyId>,
    caps:[TopologyId;2],span:f64,tol:f64,
}
fn orthogonal_prism(b:&BRepTopology,g:&BrepAag,cap:TopologyId)->Option<OrthogonalPrism>{
    use EdgeAdjacencyKind::{Concave,Convex};
            let f=plane(g,cap)?;
            if !clean(g,cap,cap){return None;}
            let n=g.face_edges(cap).len();
            if !(8..=32).contains(&n)||n%2!=0{return None;}
            let face=g.face(b,cap)?;
            if face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{return None;}
            let w=g.wire(b,face.wires[0])?;
            if !w.is_closed||w.edges.len()!=n||w.edges.iter().copied().collect::<BTreeSet<_>>()!=
                g.face_edges(cap).iter().copied().collect(){return None;}
            let t=4.*g.nodes()[&cap].tolerance.max(1e-8);
            if !t.is_finite(){return None;}
            let mut adj=BTreeMap::<TopologyId,Vec<(TopologyId,TopologyId)>>::new();
            let mut points=BTreeMap::new();
            for &edge in &w.edges{
                let [(a,p),(c,q)]=edge_points(b,g,edge,t)?;
                let e=g.edge(b,edge)?;
                if !near(norm(sub(p,q)),e.range.end-e.range.start,t)||
                    !near(dot(sub(p,f.origin),f.normal),0.,t)||!near(dot(sub(q,f.origin),f.normal),0.,t){return None;}
                adj.entry(a).or_default().push((c,edge));adj.entry(c).or_default().push((a,edge));
                points.insert(a,p);points.insert(c,q);
            }
            if adj.len()!=n||adj.values().any(|v|v.len()!=2){return None;}
            let start=*adj.keys().next()?;let mut cur=start;let mut prev=None;let mut seen=BTreeSet::new();
            let mut verts=Vec::new();let mut rim=Vec::new();
            for _ in 0..n{
                if !seen.insert(cur){return None;}
                verts.push(points[&cur]);
                let &(next,e)=adj[&cur].iter().find(|(id,_)|Some(*id)!=prev)?;
                rim.push(e);prev=Some(cur);cur=next;
            }
            if cur!=start{return None;}
            let dirs=(0..n).map(|i|unit(sub(verts[(i+1)%n],verts[i]))).collect::<Option<Vec<_>>>()?;
            if (0..n).any(|i|dot(dirs[i],dirs[(i+1)%n]).abs()>1e-6){return None;}
            let x=dirs[0];let y=cross(f.normal,x);
            let chart:Vec<_>=verts.iter().map(|p|{let d=sub(*p,verts[0]);[dot(d,x),dot(d,y)]}).collect();
            if !crate::topology::aag_fold::simple_polygon(&chart,t){return None;}
            let area=(0..n).map(|i|chart[i][0]*chart[(i+1)%n][1]-chart[i][1]*chart[(i+1)%n][0]).sum::<f64>();
            if !area.is_finite()||area.abs()<=200.*t*t{return None;}
            let reflex:Vec<_>=(0..n).map(|i|dot(cross(dirs[(i+n-1)%n],dirs[i]),f.normal)*area.signum()<0.).collect();
            let walls=rim.iter().map(|&id|neighbour(g,cap,id,Convex)).collect::<Option<Vec<_>>>()?;
            if walls.iter().copied().collect::<BTreeSet<_>>().len()!=n{return None;}
            let first=rectangle(b,g,walls[0],verts[0],[dirs[0],f.normal],t)?;
            let z=if near(first.bounds[1][0],0.,t)&&first.bounds[1][1]>200.*t{f.normal}
                else if near(first.bounds[1][1],0.,t)&&first.bounds[1][0]< -200.*t{f.normal.map(|v|-v)}else{return None;};
            let span=first.bounds[1][1]-first.bounds[1][0];
            let length=|i:usize|norm(sub(verts[(i+1)%n],verts[i]));
            let mut opposite=None;let mut far_edges=Vec::new();
            for i in 0..n{
                let wall=walls[i];if !clean(g,wall,cap){return None;}
                let r=rectangle(b,g,wall,verts[i],[dirs[i],z],t)?;
                let kind=|j:usize|if reflex[j]{Concave}else{Convex};
                if !near(r.bounds[0][0],0.,t)||!near(r.bounds[0][1],length(i),t)||
                    !near(r.bounds[1][0],0.,t)||!near(r.bounds[1][1],span,t)||r.edges[2]!=rim[i]||
                    neighbour(g,wall,r.edges[0],kind(i))!=Some(walls[(i+n-1)%n])||
                    neighbour(g,wall,r.edges[1],kind((i+1)%n))!=Some(walls[(i+1)%n]){return None;}
                let other=neighbour(g,wall,r.edges[3],Convex)?;
                if opposite.is_some_and(|old|old!=other)||walls.contains(&other)||other==cap{return None;}
                opposite=Some(other);far_edges.push(r.edges[3]);
            }
            let other=opposite?;
            if cap>=other||!clean(g,other,cap){return None;}
            let op=plane(g,other)?;
            if !parallel(op.normal,z)||!near(dot(sub(op.origin,f.origin),z),span,t){return None;}
            let face=g.face(b,other)?;
            if face.wires.len()!=1||face.wire_roles.as_slice()!=[WireRole::Outer]{return None;}
            let w=g.wire(b,face.wires[0])?;
            if !w.is_closed||w.edges.len()!=n||far_edges.iter().copied().collect::<BTreeSet<_>>()!=
                w.edges.iter().copied().collect()||!source_wire_cycle(b,g,&w.edges){return None;}
            for &edge in &w.edges{
                if edge_points(b,g,edge,t)?.iter().any(|v|!near(dot(sub(v.1,op.origin),op.normal),0.,t)){return None;}
            }
    Some(OrthogonalPrism{verts,dirs,walls,caps:[cap,other],span,tol:t})
}

// A monotone staircase must have a continuous datum strip, two outer
// side strips and alternating terrace/riser strips spanning both caps.
// Keep each valid datum interpretation as its own candidate.
fn multilevel_step_records(b:&BRepTopology,g:&BrepAag,scale:f64,offset:usize)->Vec<SupportingEvidenceRecord>{
    use EdgeAdjacencyKind::{Concave,Convex};
    let mut out=Vec::new();
    for &cap in g.nodes().keys(){
        let Some(p)=orthogonal_prism(b,g,cap)else{continue;};
        let n=p.verts.len();let t=p.tol;let levels=(n-2)/2;
        if levels<3||!scale.is_finite()||scale<=0.0||!t.is_finite()||t<=0.0{continue;}
        for base in 0..n{
            let at=|i:usize|(base+i)%n;
            let len=|i:usize|norm(sub(p.verts[(i+1)%n],p.verts[i]));
            let x=p.dirs[base];let z=p.dirs[at(1)];
            let coord=|i:usize,axis:[f64;3]|dot(sub(p.verts[i],p.verts[base]),axis);
            // The base runs from one outer side to the other; its
            // opposite chain must advance monotonically in -x.
            if (0..n).any(|i|coord(i,z)< -t||coord(i,x)< -t||coord(i,x)>len(base)+t)||
                dot(p.dirs[at(n-1)],z)> -1.+1e-6{continue;}
            let terrace:Vec<_>=(2..n-1).step_by(2).map(at).collect();
            let risers:Vec<_>=(3..n-1).step_by(2).map(at).collect();
            if terrace.len()!=levels||risers.len()+1!=levels||
                terrace.iter().any(|&i|dot(p.dirs[i],x)> -1.+1e-6){continue;}
            let direction=dot(p.dirs[risers[0]],z);
            if direction.abs()<1.-1e-6||risers.iter().any(|&i|dot(p.dirs[i],z)*direction<1.-1e-6){continue;}
            let heights:Vec<_>=terrace.iter().map(|&i|coord(i,z)).collect();
            if heights.iter().any(|&v|!v.is_finite()||v<=200.*t)||
                heights.windows(2).any(|h|(h[1]-h[0])*direction<=200.*t){continue;}
            let steps:Vec<_>=risers.iter().map(|&i|len(i)*scale).collect();
            let widths:Vec<_>=terrace.iter().map(|&i|len(i)*scale).collect();
            let heights:Vec<_>=heights.iter().map(|&h|h*scale).collect();
            let span=p.span*scale;
            if steps.iter().chain(&widths).chain(&heights).chain(std::iter::once(&span)).any(|v|!v.is_finite()||*v<=0.){continue;}
            let mut def:Vec<_>=risers.iter().map(|&i|p.walls[i]).collect();
            let mut parts:Vec<_>=terrace.iter().map(|&i|p.walls[i]).collect();
            // Canonical ascending height order, independent of cap winding.
            let (mut widths,mut steps,mut heights)=(widths,steps,heights);
            if direction<0.{def.reverse();parts.reverse();widths.reverse();steps.reverse();heights.reverse();}
            let native=|a,b,kind|{let e=g.shared_edges(a,b);e.len()==1&&g.dihedrals().get(&e[0])==Some(&kind)};
            if !def.iter().enumerate().all(|(i,&id)|native(id,parts[i],Concave)&&native(id,parts[i+1],Convex)){continue;}
            let hosts=vec![p.walls[base],p.walls[at(1)],p.walls[at(n-1)],p.caps[0],p.caps[1]];
            let indices=|ids:&[TopologyId]|ids.iter().map(|id|g.face_index(*id)).collect::<Option<Vec<_>>>();
            let (Some(di),Some(pi),Some(hi))=(indices(&def),indices(&parts),indices(&hosts))else{continue;};
            out.push(SupportingEvidenceRecord{evidence_index:offset+out.len(),family_record_index:out.len(),
                family:"native_multilevel_step_candidate".into(),record:serde_json::json!({
                    "level_count":levels,"terrace_widths_mm":widths,"terrace_heights_mm":heights,
                    "step_heights_mm":steps,"span_mm":span,"datum_face_id":hosts[0].0,
                    "end_cap_ids":p.caps.map(|id|id.0),"automation_eligible":false,
                    "scope":"complete monotone orthogonal prism; datum interpretation provisional"}),
                defining_faces:def,constituent_faces:parts,host_faces:hosts,
                defining_face_indices:di,constituent_face_indices:pi,host_face_indices:hi,
                instance_face_groups:Vec::new(),instance_face_group_indices:Vec::new()});
        }
    }
    out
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
    let polygons=polygon_records(b,g,scale,offset+out.len());
    let islands=island_pocket_records(b,g,&polygons,scale,offset+out.len()+polygons.len());
    out.extend(polygons);out.extend(islands);
    let keyseats=keyseat_candidates(b,g,candidates,scale,offset+out.len());out.extend(keyseats);
    out.extend(open_step_records(b,g,scale,offset+out.len()));
    out.extend(straight_rib_records(b,g,scale,offset+out.len()));
    out.extend(multilevel_step_records(b,g,scale,offset+out.len()));
    out.extend(nested_pocket_records(b,g,scale,offset+out.len()));
    out
}

#[cfg(test)]
mod tests{
    use super::*;
    use cad_ir::topology::{SurfaceGeometry, Point3, Direction3, ParameterRange};
    use crate::machining::test_support::{Builder,P,xy,yz,xz};
    #[test]
    fn joined_transition_contacts_require_both_physical_chains(){
        let p=|id,x,y,z|(TopologyId(id),[x,y,z]);
        let a=(TopologyId(30),[p(1,1.,0.,0.),p(2,1.,5.,0.)],[p(4,0.,0.,1.),p(5,0.,5.,1.)]);
        let c=(TopologyId(31),[p(3,1.,10.,0.),p(2,1.,5.,0.)],[p(6,0.,10.,1.),p(5,0.,5.,1.)]);
        let join=|rows:&mut [(TopologyId,ContactEnds,ContactEnds)]|joined_contacts(rows,[0.;3],[0.,1.,0.],1e-7);
        let (floor,wall)=join(&mut [c,a]).unwrap();
        assert_eq!((floor[0].0,floor[1].0),(TopologyId(1),TopologyId(3)));
        assert_eq!((wall[0].0,wall[1].0),(TopologyId(4),TopologyId(6)));
        let mut broken=c;broken.2[1].0=TopologyId(99);
        assert!(join(&mut [a,broken]).is_none());
        let mut gap=c;gap.1[1].1[1]=6.;gap.2[1].1[1]=6.;
        assert!(join(&mut [a,gap]).is_none());
        let mut skew=c;skew.2[0].1[1]=11.;
        assert!(join(&mut [a,skew]).is_none());
        assert!(join(&mut [a,a]).is_none());
    }
    #[test]
    fn split_chamfers_on_both_walls_preserve_native_boundary_provenance(){
        use std::sync::Arc;
        use crate::topology::aag_fold::FoldedAag;
        use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};
        use EdgeAdjacencyKind::{Concave,Convex,Smooth};
        let mut b=Builder::new();
        // Extruded notched cross section with both bottom chamfers split
        // at y=4. The neighbouring floor and walls share the same vertices.
        let section=[[-2,-2],[6,-2],[6,3],[4,3],[4,1],[3,0],[1,0],[0,1],[0,3],[-2,3]];
        let point=|i:usize,y:i32|{let [x,z]=section[i];[x,y,z]};
        for i in 0..section.len(){
            let j=(i+1)%section.len();
            let normal=unit([f64::from(section[j][1]-section[i][1]),0.,f64::from(section[i][0]-section[j][0])]).unwrap();
            if i==4||i==6{
                for (k,(lo,hi)) in [(0,4),(4,8)].into_iter().enumerate(){
                    b.face(10+i as u64+10*k as u64,normal,&[vec![point(i,lo),point(j,lo),point(j,hi),point(i,hi)]]);
                }
            }else{
                let mut ring=vec![point(i,0),point(j,0)];
                if j==4||j==5||j==6||j==7{ring.push(point(j,4));}
                ring.extend([point(j,8),point(i,8)]);
                if i==4||i==5||i==6||i==7{ring.push(point(i,4));}
                b.face(10+i as u64,normal,&[ring]);
            }
        }
        for (id,y) in [(30,0),(31,8)]{
            b.face(id,[0.,1.,0.],&[(0..section.len()).map(|i|point(i,y)).collect()]);
        }
        let b=b.finish();let mut g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let right=[14,24];let left=[16,26];
        let labels=g.edges().iter().map(|(&id,e)|{
            let fs:Vec<_>=e.faces.iter().map(|f|f.0).collect();
            let is_pair=|a,b|fs.contains(&a)&&fs.contains(&b);
            let kind=if is_pair(14,24)||is_pair(16,26){Smooth}
                else if right.iter().any(|&i|is_pair(i,13)||is_pair(i,15))||
                    left.iter().any(|&i|is_pair(i,17)||is_pair(i,15)){Concave}else{Convex};
            (id,kind)
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let make=|kind,face,related:Vec<u64>|TopoGeomFeature{kind,entity_id:TopologyId(face),entity_kind:"Face",
            related_entity_ids:related.into_iter().map(TopologyId).collect(),detail:String::new()};
        let mut features=Vec::new();
        for (members,wall) in [(right,13),(left,17)]{
            for id in members{features.push(make(TopoGeomFeatureKind::ChamferTransitionFace,id,vec![15,wall]));}
            features.push(make(TopoGeomFeatureKind::ContinuousChamferGroup,members[0],vec![members[1]]));
        }
        let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
        assert_eq!(fold.hidden().len(),4);
        let result=folded_candidates(&b,&g,&fold,1.);
        let hit=result.iter().find(|f|f.entity_id==TopologyId(15)).expect("missing split-chamfer floor candidate");
        let expected:BTreeSet<_>=[13,17,14,24,16,26,12,18,30,31].into_iter().map(TopologyId).collect();
        assert_eq!(hit.related_entity_ids.iter().copied().collect::<BTreeSet<_>>(),expected);
        assert!(hit.detail.contains("局部支撑深度 3.000000 mm"));
        let seam=g.shared_edges(TopologyId(14),TopologyId(24))[0];
        let mut bad=labels;bad.insert(seam,Convex);g.set_dihedrals(&bad,DihedralSource::Occt);
        let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
        assert!(folded_candidates(&b,&g,&fold,1.).iter().all(|f|f.entity_id!=TopologyId(15)));
    }
    #[test]
    fn four_independent_chamfer_groups_recover_common_mouth_depth(){
        use std::sync::Arc;
        use crate::topology::aag_fold::FoldedAag;
        use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};
        use EdgeAdjacencyKind::{Concave,Convex,Smooth};
        let mut builder=Builder::new();
        // Two bottom and two mouth chamfers, each split at y=4.
        let section=[[-2,-2],[8,-2],[8,5],[6,5],[5,4],[5,1],[4,0],[2,0],[1,1],[1,4],[0,5],[-2,5]];
        let point=|i:usize,y:i32|{let [x,z]=section[i];[x,y,z]};
        let split=[3usize,5,7,9];
        for i in 0..section.len(){
            let j=(i+1)%section.len();
            let normal=unit([f64::from(section[j][1]-section[i][1]),0.,f64::from(section[i][0]-section[j][0])]).unwrap();
            if split.contains(&i){
                for (k,(lo,hi)) in [(0,4),(4,8)].into_iter().enumerate(){
                    builder.face(10+i as u64+100*k as u64,normal,&[vec![point(i,lo),point(j,lo),point(j,hi),point(i,hi)]]);
                }
            }else{
                let mut ring=vec![point(i,0),point(j,0)];
                // A vertex lies at a split transition endpoint if either
                // adjacent section segment is split.
                if split.contains(&j){ring.push(point(j,4));}
                ring.extend([point(j,8),point(i,8)]);
                if split.contains(&((i+section.len()-1)%section.len())){ring.push(point(i,4));}
                builder.face(10+i as u64,normal,&[ring]);
            }
        }
        for (id,y) in [(200,0),(201,8)]{
            builder.face(id,[0.,1.,0.],&[(0..section.len()).map(|i|point(i,y)).collect()]);
        }
        let b=builder.finish();let mut g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let groups=[([13u64,113],[12u64,14],Convex),([15,115],[14,16],Concave),
            ([17,117],[16,18],Concave),([19,119],[18,20],Convex)];
        let labels=g.edges().iter().map(|(&id,e)|{
            let pair=|a,b|e.faces.contains(&TopologyId(a))&&e.faces.contains(&TopologyId(b));
            let mut kind=Convex;
            for (members,hosts,sharp) in groups{
                if pair(members[0],members[1]){kind=Smooth;}
                else if members.iter().any(|&m|hosts.iter().any(|&h|pair(m,h))){kind=sharp;}
            }
            (id,kind)
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let make=|kind,face,related:Vec<u64>|TopoGeomFeature{kind,entity_id:TopologyId(face),entity_kind:"Face",
            related_entity_ids:related.into_iter().map(TopologyId).collect(),detail:String::new()};
        let mut features=Vec::new();
        for (members,hosts,_) in groups{
            for id in members{features.push(make(TopoGeomFeatureKind::ChamferTransitionFace,id,hosts.to_vec()));}
            features.push(make(TopoGeomFeatureKind::ContinuousChamferGroup,members[0],vec![members[1]]));
        }
        let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
        assert_eq!(fold.hidden().len(),8);
        let result=folded_candidates(&b,&g,&fold,1.);
        let hit=result.iter().find(|f|f.entity_id==TopologyId(16)).expect("missing four-group recess");
        let expected:BTreeSet<_>=[12,13,113,14,15,115,17,117,18,19,119,20,200,201].into_iter().map(TopologyId).collect();
        assert_eq!(hit.related_entity_ids.iter().copied().collect::<BTreeSet<_>>(),expected);
        assert!(hit.detail.contains("局部支撑深度 5.000000 mm"));
        assert!(hit.detail.contains("真实开放端外环接触链验证 2/2"));
        let end_edge=g.shared_edges(TopologyId(16),TopologyId(200))[0];
        let mut wrong_end=labels.clone();wrong_end.insert(end_edge,Concave);
        let mut end_graph=g.clone();end_graph.set_dihedrals(&wrong_end,DihedralSource::Occt);
        let end_fold=FoldedAag::from_native_transitions(Arc::new(end_graph.clone()),&features);
        let partial=folded_candidates(&b,&end_graph,&end_fold,1.);
        let hit=partial.iter().find(|f|f.entity_id==TopologyId(16)).unwrap();
        assert!(hit.detail.contains("真实开放端外环接触链验证 1/2"));
        assert!(!hit.related_entity_ids.contains(&TopologyId(200)));
        assert!(hit.related_entity_ids.contains(&TopologyId(201)));
        let edge=g.shared_edges(TopologyId(13),TopologyId(14))[0];
        let mut wrong=labels;wrong.insert(edge,Concave);g.set_dihedrals(&wrong,DihedralSource::Occt);
        let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
        let result=folded_candidates(&b,&g,&fold,1.);
        let hit=result.iter().find(|f|f.entity_id==TopologyId(16)).expect("bottom evidence must survive");
        assert!(hit.detail.contains("槽口及深度未验证"));
        assert!(!hit.related_entity_ids.contains(&TopologyId(13)));
    }
    #[test]
    fn terminal_outer_wire_requires_single_physical_cycle(){
        // Reuse the complete solid pocket fixture instead of declaring a
        // standalone face to be a closed solid.
        let (b,g,_)=fixture(Kind::Pocket);
        let face=g.face(&b,TopologyId(6)).unwrap();
        let outer=&g.wire(&b,face.wires[0]).unwrap().edges;
        let inner=&g.wire(&b,face.wires[1]).unwrap().edges;
        assert!(source_wire_cycle(&b,&g,outer));
        let mut reversed=outer.clone();reversed.reverse();
        assert!(source_wire_cycle(&b,&g,&reversed));
        let mut disconnected=outer.clone();disconnected.extend(inner.iter().copied());
        assert!(!source_wire_cycle(&b,&g,&disconnected));
        assert!(!source_wire_cycle(&b,&g,&outer[..3]));
        let mut duplicate=outer.clone();duplicate.push(outer[0]);
        assert!(!source_wire_cycle(&b,&g,&duplicate));
    }
    #[test]
    fn folded_chamfer_pocket_requires_two_real_end_walls_and_one_inner_loop(){
        use std::sync::Arc;
        use crate::topology::aag_fold::FoldedAag;
        use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};
        use EdgeAdjacencyKind::{Concave,Convex};
        let mut builder=Builder::new();
        builder.face(1,[0.,0.,1.],&[xy(1,3,0,8,0)]);
        builder.face(2,[1.,0.,0.],&[yz(0,0,8,1,3)]);
        builder.face(3,[1.,0.,0.],&[yz(4,0,8,1,3)]);
        builder.face(7,[1.,0.,1.],&[vec![[0,0,1],[1,0,0],[1,8,0],[0,8,1]]]);
        builder.face(8,[-1.,0.,1.],&[vec![[3,0,0],[4,0,1],[4,8,1],[3,8,0]]]);
        for (id,y) in [(4,0),(5,8)]{
            builder.face(id,[0.,1.,0.],&[vec![[0,y,3],[0,y,1],[1,y,0],[3,y,0],[4,y,1],[4,y,3]]]);
        }
        builder.face(6,[0.,0.,1.],&[xy(-2,6,-2,10,3),xy(0,4,0,8,3)]);
        builder.face(10,[1.,0.,0.],&[yz(-2,-2,10,-2,3)]);
        builder.face(11,[1.,0.,0.],&[yz(6,-2,10,-2,3)]);
        builder.face(12,[0.,1.,0.],&[xz(-2,-2,6,-2,3)]);
        builder.face(13,[0.,1.,0.],&[xz(10,-2,6,-2,3)]);
        builder.face(14,[0.,0.,1.],&[xy(-2,6,-2,10,-2)]);
        let b=builder.finish();let mut g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let interior=[1,2,3,4,5,7,8];
        let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|{
            let kind=if e.faces.iter().all(|f|interior.contains(&f.0)){Concave}else{Convex};
            (id,kind)
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let features:Vec<_>=[(7,2),(8,3)].into_iter().map(|(face,wall)|TopoGeomFeature{
            kind:TopoGeomFeatureKind::ChamferTransitionFace,entity_id:TopologyId(face),entity_kind:"Face",
            related_entity_ids:vec![TopologyId(1),TopologyId(wall)],detail:String::new()}).collect();
        let inspect=|g:&BrepAag|{
            let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
            folded_candidates(&b,g,&fold,1.).into_iter().find(|f|f.entity_id==TopologyId(1)).unwrap()
        };
        let hit=inspect(&g);
        assert!(hit.detail.contains("真实封闭端壁验证 2/2"));
        assert!(hit.detail.contains("同一入口面完整真实内环已验证"));
        assert_eq!(hit.related_entity_ids.iter().copied().collect::<BTreeSet<_>>(),
            [2,3,4,5,6,7,8].into_iter().map(TopologyId).collect());
        let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
        let (_,records)=folded_candidates_with_records(&b,&g,&fold,1.,42);
        assert_eq!(records.len(),1);
        let r=&records[0];
        assert_eq!(r.evidence_index,42);
        assert_eq!(r.host_faces,vec![TopologyId(6)]);
        assert_eq!(r.constituent_faces,[2,3,4,5,7,8].into_iter().map(TopologyId).collect::<Vec<_>>());
        assert_eq!(r.record["automation_eligible"].as_bool(),Some(false));
        use crate::machining::feature_instances::{build,Family};
        let inventory=build(&g,&records,&[],1.,100);
        assert_eq!(inventory.instances.len(),1);
        assert_eq!(inventory.instances[0].key.family,Family::FoldedRectangularPocketCandidate);
        assert_eq!(inventory.instances[0].key.bottom,vec![TopologyId(1)]);
        let mut forged=r.clone();
        forged.record["mouth_edge_ids"]=serde_json::json!([999u64,998,997,996]);
        let mut unsafe_record=r.clone();
        unsafe_record.record["automation_eligible"]=serde_json::json!(true);
        let invalid=build(&g,&[forged,unsafe_record],&[],1.,100);
        assert_eq!(invalid.rejected,2);
        assert!(invalid.instances.is_empty());
        let mut duplicate=r.clone();
        duplicate.record["depth_mm"]=serde_json::json!(4.);
        let conflict=build(&g,&[r.clone(),duplicate],&[],1.,100);
        assert_eq!(conflict.instances.len(),1);
        assert!(conflict.instances[0].inconsistent_duplicate);
        let end_edge=g.shared_edges(TopologyId(4),TopologyId(2))[0];
        let mut wrong=labels.clone();wrong.insert(end_edge,Convex);
        g.set_dihedrals(&wrong,DihedralSource::Occt);
        let hit=inspect(&g);
        assert!(hit.detail.contains("真实封闭端壁验证 1/2"));
        assert!(!hit.detail.contains("同一入口面完整真实内环已验证"));
        assert!(!hit.related_entity_ids.contains(&TopologyId(4)));
        let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
        assert!(folded_candidates_with_records(&b,&g,&fold,1.,0).1.is_empty());
        // A geometrically closed boundary classified as an outer wire
        // must never establish an inner-mouth witness.
        let mut wrong_b=b.clone();
        let face=wrong_b.faces.iter_mut().find(|f|f.id==TopologyId(6)).unwrap();
        face.wire_roles[1]=WireRole::Outer;
        if let Ok(mut wrong_g)=BrepAag::index(&wrong_b){
            wrong_g.set_dihedrals(&labels,DihedralSource::Occt);
            let fold=FoldedAag::from_native_transitions(Arc::new(wrong_g.clone()),&features);
            assert!(folded_candidates(&wrong_b,&wrong_g,&fold,1.).iter().all(|f|
                !f.detail.contains("同一入口面完整真实内环已验证")));
        }
    }
    #[test]
    fn folded_fillet_pocket_validates_terminal_quarter_arcs(){
        use std::sync::Arc;
        use crate::topology::aag_fold::FoldedAag;
        use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};
        use EdgeAdjacencyKind::{Concave,Convex,Smooth};
        let mut builder=Builder::new();
        builder.face(1,[0.,0.,1.],&[xy(1,3,0,8,0)]);
        builder.face(2,[1.,0.,0.],&[yz(0,0,8,1,3)]);
        builder.face(3,[1.,0.,0.],&[yz(4,0,8,1,3)]);
        builder.face(7,[1.,0.,1.],&[vec![[0,0,1],[1,0,0],[1,8,0],[0,8,1]]]);
        builder.face(8,[-1.,0.,1.],&[vec![[3,0,0],[4,0,1],[4,8,1],[3,8,0]]]);
        for (id,y) in [(4,0),(5,8)]{
            builder.face(id,[0.,1.,0.],&[vec![[0,y,3],[0,y,1],[1,y,0],[3,y,0],[4,y,1],[4,y,3]]]);
        }
        builder.face(6,[0.,0.,1.],&[xy(-2,6,-2,10,3),xy(0,4,0,8,3)]);
        builder.face(10,[1.,0.,0.],&[yz(-2,-2,10,-2,3)]);
        builder.face(11,[1.,0.,0.],&[yz(6,-2,10,-2,3)]);
        builder.face(12,[0.,1.,0.],&[xz(-2,-2,6,-2,3)]);
        builder.face(13,[0.,1.,0.],&[xz(10,-2,6,-2,3)]);
        builder.face(14,[0.,0.,1.],&[xy(-2,6,-2,10,-2)]);
        let mut b=builder.finish();
        let initial=BrepAag::index(&b).unwrap();
        let mut bad_arc=None;
        for (id,x) in [(7,1.),(8,3.)]{
            let face=b.faces.iter_mut().find(|f|f.id==TopologyId(id)).unwrap();
            face.surface=SurfaceGeometry::Cylinder{origin:Point3([x,0.,1.]),axis:Direction3([0.,1.,0.]),radius:1.};
            for (end,y) in [(4,0.),(5,8.)]{
                let edge=initial.shared_edges(TopologyId(id),TopologyId(end))[0];
                let e=b.edges.iter_mut().find(|e|e.id==edge).unwrap();
                e.curve=CurveGeometry::Circle{center:Point3([x,y,1.]),axis:Direction3([0.,1.,0.]),radius:1., ref_dir: None};
                e.range.start=0.;e.range.end=std::f64::consts::FRAC_PI_2;
                if id==7&&end==4{bad_arc=Some(edge);}
            }
        }
        let mut g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let interior=[1,2,3,4,5,7,8];
        let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|{
            let pair=|a,b|e.faces.contains(&TopologyId(a))&&e.faces.contains(&TopologyId(b));
            let kind=if pair(1,7)||pair(2,7)||pair(1,8)||pair(3,8){Smooth}
                else if e.faces.iter().all(|f|interior.contains(&f.0)){Concave}else{Convex};
            (id,kind)
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let features:Vec<_>=[(7,2),(8,3)].into_iter().map(|(face,wall)|TopoGeomFeature{
            kind:TopoGeomFeatureKind::FilletTransitionFace,entity_id:TopologyId(face),entity_kind:"Face",
            related_entity_ids:vec![TopologyId(1),TopologyId(wall)],detail:String::new()}).collect();
        let inspect=|g:&BrepAag|{
            let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
            folded_candidates(&b,g,&fold,1.).into_iter().find(|f|f.entity_id==TopologyId(1)).unwrap()
        };
        let hit=inspect(&g);
        assert!(hit.detail.contains("真实封闭端壁验证 2/2"));
        assert!(hit.detail.contains("同一入口面完整真实内环已验证"));
        assert_eq!(hit.related_entity_ids.iter().copied().collect::<BTreeSet<_>>(),
            [2,3,4,5,6,7,8].into_iter().map(TopologyId).collect());
        // Same endpoints but an incorrect major trim is not valid evidence.
        let arc=bad_arc.unwrap();
        let mut wrong=b.clone();
        wrong.edges.iter_mut().find(|e|e.id==arc).unwrap().range.end=3.*std::f64::consts::FRAC_PI_2;
        assert!(terminal_contact_points(&wrong,&g,arc,TopologyId(7),[0.,1.,0.],1e-6).is_none());
        let mut wrong_g=BrepAag::index(&wrong).unwrap();
        wrong_g.set_dihedrals(&labels,DihedralSource::Occt);
        let fold=FoldedAag::from_native_transitions(Arc::new(wrong_g.clone()),&features);
        let hit=folded_candidates(&wrong,&wrong_g,&fold,1.).into_iter().find(|f|f.entity_id==TopologyId(1)).unwrap();
        assert!(hit.detail.contains("真实封闭端壁验证 1/2"));
        assert!(!hit.detail.contains("同一入口面完整真实内环已验证"));
        let mut wrong=b.clone();
        let edge=wrong.edges.iter_mut().find(|e|e.id==arc).unwrap();
        if let CurveGeometry::Circle{radius,..}=&mut edge.curve{*radius=1.25;}
        assert!(terminal_contact_points(&wrong,&g,arc,TopologyId(7),[0.,1.,0.],1e-6).is_none());
        assert!(terminal_contact_points(&b,&g,arc,TopologyId(8),[0.,1.,0.],1e-6).is_none());
        let mut chord=b.clone();
        let edge=chord.edges.iter_mut().find(|e|e.id==arc).unwrap();
        let p=g.vertex(&b,edge.vertices[0]).unwrap().point.0;
        let q=g.vertex(&b,edge.vertices[1]).unwrap().point.0;
        edge.curve=CurveGeometry::Line{origin:Point3(p),direction:Direction3(unit(sub(q,p)).unwrap())};
        edge.range.start=0.;edge.range.end=norm(sub(q,p));
        assert!(terminal_contact_points(&chord,&g,arc,TopologyId(7),[0.,1.,0.],1e-6).is_none());
    }
    #[test]
    fn folded_pocket_with_side_mouth_chamfers_requires_exact_inner_wire(){
        use std::sync::Arc;
        use crate::topology::aag_fold::FoldedAag;
        use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};
        use EdgeAdjacencyKind::{Concave,Convex};
        for bottom_blend in [true,false]{
        let mut builder=Builder::new();
        if bottom_blend{
            builder.face(1,[0.,0.,1.],&[xy(1,3,0,8,0)]);
            builder.face(2,[1.,0.,0.],&[yz(0,0,8,1,3)]);
            builder.face(3,[1.,0.,0.],&[yz(4,0,8,1,3)]);
            builder.face(7,[1.,0.,1.],&[vec![[0,0,1],[1,0,0],[1,8,0],[0,8,1]]]);
            builder.face(8,[-1.,0.,1.],&[vec![[3,0,0],[4,0,1],[4,8,1],[3,8,0]]]);
        }else{
            builder.face(1,[0.,0.,1.],&[xy(0,4,0,8,0)]);
            builder.face(2,[1.,0.,0.],&[yz(0,0,8,0,3)]);
            builder.face(3,[1.,0.,0.],&[yz(4,0,8,0,3)]);
        }
        builder.face(15,[1.,0.,1.],&[vec![[-1,0,4],[0,0,3],[0,8,3],[-1,8,4]]]);
        builder.face(16,[-1.,0.,1.],&[vec![[4,0,3],[5,0,4],[5,8,4],[4,8,3]]]);
        for (id,y) in [(4,0),(5,8)]{
            let ring=if bottom_blend{vec![[-1,y,4],[0,y,3],[0,y,1],[1,y,0],
                [3,y,0],[4,y,1],[4,y,3],[5,y,4]]}
                else{vec![[-1,y,4],[0,y,3],[0,y,0],[4,y,0],[4,y,3],[5,y,4]]};
            builder.face(id,[0.,1.,0.],&[ring]);
        }
        builder.face(6,[0.,0.,1.],&[xy(-3,7,-2,10,4),xy(-1,5,0,8,4)]);
        builder.face(10,[1.,0.,0.],&[yz(-3,-2,10,-2,4)]);
        builder.face(11,[1.,0.,0.],&[yz(7,-2,10,-2,4)]);
        builder.face(12,[0.,1.,0.],&[xz(-2,-3,7,-2,4)]);
        builder.face(13,[0.,1.,0.],&[xz(10,-3,7,-2,4)]);
        builder.face(14,[0.,0.,1.],&[xy(-3,7,-2,10,-2)]);
        let b=builder.finish();let mut g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let inside=[1,2,3,4,5,7,8,15,16];
        let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|{
            let pair=|a,b|e.faces.contains(&TopologyId(a))&&e.faces.contains(&TopologyId(b));
            let kind=if pair(2,15)||pair(3,16){Convex}
                else if e.faces.iter().all(|f|inside.contains(&f.0)){Concave}else{Convex};
            (id,kind)
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let features:Vec<_>=[(7,1,2),(8,1,3),(15,2,6),(16,3,6)].into_iter()
            .filter(|(id,_,_)|bottom_blend||*id>=15)
            .map(|(id,a,c)|TopoGeomFeature{kind:TopoGeomFeatureKind::ChamferTransitionFace,
                entity_id:TopologyId(id),entity_kind:"Face",related_entity_ids:vec![TopologyId(a),TopologyId(c)],
                detail:String::new()}).collect();
        let inspect=|g:&BrepAag|{
            let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
            folded_candidates(&b,g,&fold,1.).into_iter().find(|f|f.entity_id==TopologyId(1)).unwrap()
        };
        let hit=inspect(&g);
        assert!(hit.detail.contains("局部支撑深度 4.000000 mm"));
        assert!(hit.detail.contains("真实封闭端壁验证 2/2"));
        assert!(hit.detail.contains("同一入口面完整真实内环已验证"));
        let expected:BTreeSet<_>=[2,3,4,5,6,7,8,15,16].into_iter()
            .filter(|id|bottom_blend||!matches!(*id,7|8)).map(TopologyId).collect();
        assert_eq!(hit.related_entity_ids.iter().copied().collect::<BTreeSet<_>>(),expected);
        // A wrong corner contact must invalidate only that terminal.
        let corner=g.shared_edges(TopologyId(15),TopologyId(4))[0];
        let mut wrong=labels.clone();wrong.insert(corner,Convex);
        g.set_dihedrals(&wrong,DihedralSource::Occt);
        let hit=inspect(&g);
        assert!(hit.detail.contains("真实封闭端壁验证 1/2"));
        assert!(!hit.detail.contains("同一入口面完整真实内环已验证"));
        // A wrong convex mouth label must not erase the bottom hypothesis.
        let rim=g.shared_edges(TopologyId(15),TopologyId(6))[0];
        let mut wrong=labels;wrong.insert(rim,Concave);
        g.set_dihedrals(&wrong,DihedralSource::Occt);
        if bottom_blend{
            let hit=inspect(&g);
            assert!(hit.detail.contains("槽口及深度未验证"));
            assert!(!hit.related_entity_ids.contains(&TopologyId(15)));
        }else{
            let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
            assert!(folded_candidates(&b,&g,&fold,1.).iter().all(|f|f.entity_id!=TopologyId(1)));
        }
        }
    }
    #[test]
    fn end_wall_mouth_chamfers_require_full_corner_and_rim_evidence(){
        use std::sync::Arc;
        use crate::topology::aag_fold::FoldedAag;
        use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};
        use EdgeAdjacencyKind::{Concave,Convex};
        let mut builder=Builder::new();
        builder.face(1,[0.,0.,1.],&[xy(0,4,0,8,0)]);
        for (id,x) in [(2,0),(3,4)]{
            builder.face(id,[1.,0.,0.],&[vec![[x,0,0],[x,8,0],[x,8,3],
                [x,9,4],[x,-1,4],[x,0,3]]]);
        }
        for (id,y) in [(4,0),(5,8)]{
            builder.face(id,[0.,1.,0.],&[xz(y,0,4,0,3)]);
        }
        builder.face(7,[0.,1.,1.],&[vec![[0,0,3],[4,0,3],[4,-1,4],[0,-1,4]]]);
        builder.face(8,[0.,-1.,1.],&[vec![[0,8,3],[4,8,3],[4,9,4],[0,9,4]]]);
        builder.face(6,[0.,0.,1.],&[xy(-2,6,-3,11,4),xy(0,4,-1,9,4)]);
        builder.face(10,[1.,0.,0.],&[yz(-2,-3,11,-2,4)]);
        builder.face(11,[1.,0.,0.],&[yz(6,-3,11,-2,4)]);
        builder.face(12,[0.,1.,0.],&[xz(-3,-2,6,-2,4)]);
        builder.face(13,[0.,1.,0.],&[xz(11,-2,6,-2,4)]);
        builder.face(14,[0.,0.,1.],&[xy(-2,6,-3,11,-2)]);
        let b=builder.finish();let mut g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|{
            let pair=|a,b|e.faces.contains(&TopologyId(a))&&e.faces.contains(&TopologyId(b));
            let kind=if pair(4,7)||pair(5,8){Convex}
                else if e.faces.iter().all(|f|[1,2,3,4,5,7,8].contains(&f.0)){Concave}else{Convex};
            (id,kind)
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let features:Vec<_>=[(7,4),(8,5)].into_iter().map(|(id,wall)|TopoGeomFeature{
            kind:TopoGeomFeatureKind::ChamferTransitionFace,entity_id:TopologyId(id),entity_kind:"Face",
            related_entity_ids:vec![TopologyId(wall),TopologyId(6)],detail:String::new()}).collect();
        let inspect=|g:&BrepAag,features:&[TopoGeomFeature]|{
            let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),features);
            folded_candidates(&b,g,&fold,1.).into_iter().find(|f|f.entity_id==TopologyId(1))
        };
        let hit=inspect(&g,&features).expect("end-wall chamfer pocket");
        assert!(hit.detail.contains("局部支撑深度 4.000000 mm"));
        assert!(hit.detail.contains("端壁槽口倒角验证 2/2"));
        assert!(hit.detail.contains("同一入口面完整真实内环已验证"));
        assert_eq!(hit.related_entity_ids.iter().copied().collect::<BTreeSet<_>>(),
            [2,3,4,5,6,7,8].into_iter().map(TopologyId).collect());
        // Missing one independent transition cannot certify the longer rim.
        assert!(inspect(&g,&features[..1]).is_none());
        let mut bad_carrier=b.clone();
        bad_carrier.faces.iter_mut().find(|f|f.id==TopologyId(7)).unwrap().surface=
            SurfaceGeometry::Plane{origin:Point3([0.,0.,3.]),normal:Direction3([0.,-1.,1.])};
        if let Ok(mut bad_g)=BrepAag::index(&bad_carrier){
            bad_g.set_dihedrals(&labels,DihedralSource::Occt);
            let fold=FoldedAag::from_native_transitions(Arc::new(bad_g.clone()),&features);
            assert!(folded_candidates(&bad_carrier,&bad_g,&fold,1.).iter().all(|f|f.entity_id!=TopologyId(1)));
        }
        let corner=g.shared_edges(TopologyId(7),TopologyId(2))[0];
        let mut wrong=labels.clone();wrong.insert(corner,Convex);
        g.set_dihedrals(&wrong,DihedralSource::Occt);
        assert!(inspect(&g,&features).is_none());
        let rim=g.shared_edges(TopologyId(8),TopologyId(6))[0];
        let mut wrong=labels;wrong.insert(rim,Concave);
        g.set_dihedrals(&wrong,DihedralSource::Occt);
        assert!(inspect(&g,&features).is_none());
    }
    #[test]
    fn end_wall_mouth_fillets_and_mixed_blends_require_true_quarter_trims(){
        use std::sync::Arc;
        use crate::topology::aag_fold::FoldedAag;
        use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};
        use EdgeAdjacencyKind::{Concave,Convex,Smooth};
        for rounded in [[true,true],[true,false]]{
        let mut builder=Builder::new();
        builder.face(1,[0.,0.,1.],&[xy(0,4,0,8,0)]);
        for (id,x) in [(2,0),(3,4)]{
            builder.face(id,[1.,0.,0.],&[vec![[x,0,0],[x,8,0],[x,8,3],
                [x,9,4],[x,-1,4],[x,0,3]]]);
        }
        for (id,y) in [(4,0),(5,8)]{
            builder.face(id,[0.,1.,0.],&[xz(y,0,4,0,3)]);
        }
        builder.face(7,[0.,1.,1.],&[vec![[0,0,3],[4,0,3],[4,-1,4],[0,-1,4]]]);
        builder.face(8,[0.,-1.,1.],&[vec![[0,8,3],[4,8,3],[4,9,4],[0,9,4]]]);
        builder.face(6,[0.,0.,1.],&[xy(-2,6,-3,11,4),xy(0,4,-1,9,4)]);
        builder.face(10,[1.,0.,0.],&[yz(-2,-3,11,-2,4)]);
        builder.face(11,[1.,0.,0.],&[yz(6,-3,11,-2,4)]);
        builder.face(12,[0.,1.,0.],&[xz(-3,-2,6,-2,4)]);
        builder.face(13,[0.,1.,0.],&[xz(11,-2,6,-2,4)]);
        builder.face(14,[0.,0.,1.],&[xy(-2,6,-3,11,-2)]);
        let mut b=builder.finish();
        let initial=BrepAag::index(&b).unwrap();
        let mut bad_arc=None;
        for (i,(id,y)) in [(7,-1.),(8,9.)].into_iter().enumerate(){
            if !rounded[i]{continue;}
            b.faces.iter_mut().find(|f|f.id==TopologyId(id)).unwrap().surface=
                SurfaceGeometry::Cylinder{origin:Point3([0.,y,3.]),axis:Direction3([1.,0.,0.]),radius:1.};
            for (wall,x) in [(2,0.),(3,4.)]{
                let arc=initial.shared_edges(TopologyId(id),TopologyId(wall))[0];
                let edge=b.edges.iter_mut().find(|e|e.id==arc).unwrap();
                edge.curve=CurveGeometry::Circle{center:Point3([x,y,3.]),axis:Direction3([1.,0.,0.]),radius:1., ref_dir: None};
                edge.range.start=0.;edge.range.end=std::f64::consts::FRAC_PI_2;
                if i==0&&wall==2{bad_arc=Some(arc);}
            }
        }
        let mut g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|{
            let pair=|a,b|e.faces.contains(&TopologyId(a))&&e.faces.contains(&TopologyId(b));
            let kind=if rounded[0]&&(pair(4,7)||pair(6,7))||
                rounded[1]&&(pair(5,8)||pair(6,8)){Smooth}
                else if pair(4,7)||pair(5,8){Convex}
                else if e.faces.iter().all(|f|[1,2,3,4,5,7,8].contains(&f.0)){Concave}else{Convex};
            (id,kind)
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let features:Vec<_>=[(7,4),(8,5)].into_iter().map(|(id,wall)|TopoGeomFeature{
            kind:if rounded[(id-7) as usize]{TopoGeomFeatureKind::FilletTransitionFace}else{TopoGeomFeatureKind::ChamferTransitionFace},entity_id:TopologyId(id),entity_kind:"Face",
            related_entity_ids:vec![TopologyId(wall),TopologyId(6)],detail:String::new()}).collect();
        let inspect=|g:&BrepAag,features:&[TopoGeomFeature]|{
            let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),features);
            folded_candidates(&b,g,&fold,1.).into_iter().find(|f|f.entity_id==TopologyId(1))
        };
        let hit=inspect(&g,&features).expect("end-wall chamfer pocket");
        assert!(hit.detail.contains("局部支撑深度 4.000000 mm"));
        let count=rounded.iter().filter(|&&v|v).count();
        assert!(hit.detail.contains(&format!("端壁槽口圆角验证 {}/2",count)));
        if count==1{assert!(hit.detail.contains("端壁槽口倒角验证 1/2"));}
        assert!(hit.detail.contains("同一入口面完整真实内环已验证"));
        assert_eq!(hit.related_entity_ids.iter().copied().collect::<BTreeSet<_>>(),
            [2,3,4,5,6,7,8].into_iter().map(TopologyId).collect());
        // A missing or geometrically invalid side trim must invalidate
        // the extended mouth, even if all original endpoint IDs survive.
        let arc=bad_arc.unwrap();
        let mut wrong=b.clone();
        wrong.edges.iter_mut().find(|e|e.id==arc).unwrap().range.end=3.*std::f64::consts::FRAC_PI_2;
        let mut wrong_g=BrepAag::index(&wrong).unwrap();
        wrong_g.set_dihedrals(&labels,DihedralSource::Occt);
        let fold=FoldedAag::from_native_transitions(Arc::new(wrong_g.clone()),&features);
        assert!(folded_candidates(&wrong,&wrong_g,&fold,1.).iter().all(|f|f.entity_id!=TopologyId(1)));
        let mut wrong=b.clone();
        wrong.faces.iter_mut().find(|f|f.id==TopologyId(7)).unwrap().surface=
            SurfaceGeometry::Cylinder{origin:Point3([0.,1.,3.]),axis:Direction3([1.,0.,0.]),radius:1.};
        let mut wrong_g=BrepAag::index(&wrong).unwrap();
        wrong_g.set_dihedrals(&labels,DihedralSource::Occt);
        let fold=FoldedAag::from_native_transitions(Arc::new(wrong_g.clone()),&features);
        assert!(folded_candidates(&wrong,&wrong_g,&fold,1.).iter().all(|f|f.entity_id!=TopologyId(1)));
        }
    }
    #[test]
    fn end_floor_blends_require_real_side_contacts_and_complete_mouth(){
        use std::sync::Arc;
        use crate::topology::aag_fold::FoldedAag;
        use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};
        use EdgeAdjacencyKind::{Concave,Convex,Smooth};
        for round in [false,true]{
            let mut builder=Builder::new();
            builder.face(1,[0.,0.,1.],&[xy(0,4,1,7,0)]);
            for (id,x) in [(2,0),(3,4)]{
                builder.face(id,[1.,0.,0.],&[vec![[x,1,0],[x,7,0],[x,8,1],
                    [x,8,4],[x,0,4],[x,0,1]]]);
            }
            builder.face(4,[0.,1.,0.],&[xz(0,0,4,1,4)]);
            builder.face(5,[0.,1.,0.],&[xz(8,0,4,1,4)]);
            builder.face(7,[0.,1.,1.],&[vec![[0,1,0],[4,1,0],[4,0,1],[0,0,1]]]);
            builder.face(8,[0.,-1.,1.],&[vec![[0,7,0],[4,7,0],[4,8,1],[0,8,1]]]);
            builder.face(6,[0.,0.,1.],&[xy(-2,6,-2,10,4),xy(0,4,0,8,4)]);
            builder.face(10,[1.,0.,0.],&[yz(-2,-2,10,-2,4)]);
            builder.face(11,[1.,0.,0.],&[yz(6,-2,10,-2,4)]);
            builder.face(12,[0.,1.,0.],&[xz(-2,-2,6,-2,4)]);
            builder.face(13,[0.,1.,0.],&[xz(10,-2,6,-2,4)]);
            builder.face(14,[0.,0.,1.],&[xy(-2,6,-2,10,-2)]);
            let mut b=builder.finish();
            let initial=BrepAag::index(&b).unwrap();
            if round{
                b.faces.iter_mut().find(|f|f.id==TopologyId(7)).unwrap().surface=
                    SurfaceGeometry::Cylinder{origin:Point3([0.,1.,1.]),axis:Direction3([1.,0.,0.]),radius:1.};
                for (wall,x) in [(2,0.),(3,4.)]{
                    let id=initial.shared_edges(TopologyId(7),TopologyId(wall))[0];
                    let edge=b.edges.iter_mut().find(|e|e.id==id).unwrap();
                    edge.curve=CurveGeometry::Circle{center:Point3([x,1.,1.]),axis:Direction3([1.,0.,0.]),radius:1., ref_dir: None};
                    edge.range.start=0.;edge.range.end=std::f64::consts::FRAC_PI_2;
                }
            }
            let mut g=BrepAag::index(&b).unwrap();
            assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
            let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|{
                let pair=|a,b|e.faces.contains(&TopologyId(a))&&e.faces.contains(&TopologyId(b));
                let kind=if round&&(pair(1,7)||pair(4,7)){Smooth}
                    else if e.faces.iter().all(|f|[1,2,3,4,5,7,8].contains(&f.0)){Concave}
                    else{Convex};
                (id,kind)
            }).collect();
            g.set_dihedrals(&labels,DihedralSource::Occt);
            let features:Vec<_>=[(7,4),(8,5)].into_iter().map(|(id,wall)|TopoGeomFeature{
                kind:if round&&id==7{TopoGeomFeatureKind::FilletTransitionFace}else{TopoGeomFeatureKind::ChamferTransitionFace},
                entity_id:TopologyId(id),entity_kind:"Face",
                related_entity_ids:vec![TopologyId(1),TopologyId(wall)],detail:String::new()}).collect();
            let inspect=|g:&BrepAag,fs:&[TopoGeomFeature]|{
                let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),fs);
                folded_candidates(&b,g,&fold,1.).into_iter().find(|f|f.entity_id==TopologyId(1))
            };
            let hit=inspect(&g,&features).expect("end-floor blend pocket");
            assert!(hit.detail.contains("端壁底部过渡面验证 2/2"));
            assert!(hit.detail.contains("同一入口面完整真实内环已验证"));
            assert!(hit.detail.contains("实际接触公共直段 6.000000 mm"));
            assert_eq!(hit.related_entity_ids.iter().copied().collect::<BTreeSet<_>>(),
                [2,3,4,5,6,7,8].into_iter().map(TopologyId).collect());
            let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
            let (_,records)=folded_candidates_with_records(&b,&g,&fold,1.,0);
            assert_eq!(records.len(),1);
            let seed=RecessFloorCandidate{floor:TopologyId(1),walls:[TopologyId(2),TopologyId(3)],
                rims:[g.shared_edges(TopologyId(1),TopologyId(2))[0],g.shared_edges(TopologyId(1),TopologyId(3))[0]],
                width:4.,common_length:6.};
            use crate::machining::feature_instances::{build,Family,RelationKind};
            let inv=build(&g,&records,&[seed],1.,100);
            assert_eq!(inv.instances.len(),2);
            assert_eq!(inv.relations.len(),1);
            assert_eq!(inv.relations[0].kind,RelationKind::Contains);
            assert_eq!(inv.instances[inv.relations[0].a].key.family,Family::FoldedRectangularPocketCandidate);
            assert!(inspect(&g,&features[..1]).is_none());
            let corner=g.shared_edges(TopologyId(7),TopologyId(2))[0];
            let mut wrong=labels.clone();wrong.insert(corner,Convex);
            g.set_dihedrals(&wrong,DihedralSource::Occt);
            assert!(inspect(&g,&features).is_none());
        }
    }
    #[test]
    fn three_host_transition_junction_keeps_physical_boundary_without_pair_suppression(){
        use std::sync::Arc;
        use crate::topology::aag_fold::{FoldedAag,junction_candidates};
        use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};
        use EdgeAdjacencyKind::{Convex,Smooth,Unknown};
        let mut b=Builder::new();
        let o=[0,0,0];let a=[4,0,0];let c=[0,4,0];let d=[0,0,4];let m=[2,2,0];
        // Closed tetrahedral solid, its sloped cap split between two
        // different host pairs; the common host has a split boundary.
        b.face(1,[0.,0.,1.],&[vec![o,a,m,c]]);
        b.face(2,[0.,1.,0.],&[vec![o,d,a]]);
        b.face(3,[1.,0.,0.],&[vec![o,c,d]]);
        b.face(4,[1.,1.,1.],&[vec![a,d,m]]);
        b.face(5,[1.,1.,1.],&[vec![m,d,c]]);
        let b=b.finish();let mut g=BrepAag::index(&b).unwrap();
        let seam=g.shared_edges(TopologyId(4),TopologyId(5))[0];
        let labels:BTreeMap<_,_>=g.edges().keys().map(|&id|(id,if id==seam{Smooth}else{Convex})).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let features:Vec<_>=[(4,2),(5,3)].into_iter().map(|(id,host)|TopoGeomFeature{
            kind:TopoGeomFeatureKind::ChamferTransitionFace,entity_id:TopologyId(id),entity_kind:"Face",
            related_entity_ids:vec![TopologyId(1),TopologyId(host)],detail:String::new()}).collect();
        let hits=junction_candidates(&b,&g,&features);
        assert_eq!(hits.len(),1);
        assert_eq!(hits[0].kind,TopoGeomFeatureKind::TransitionJunctionCandidate);
        assert_eq!(hits[0].related_entity_ids.iter().copied().collect::<BTreeSet<_>>(),
            [1,2,3,5].into_iter().map(TopologyId).collect());
        assert!(hits[0].detail.contains("4 条真实闭合边界"));
        let fold=FoldedAag::from_native_transitions(Arc::new(g.clone()),&features);
        assert!(fold.hidden().is_empty()&&fold.bridges().is_empty());
        assert!(junction_candidates(&b,&g,&features[..1]).is_empty());
        let mut duplicate=features.clone();duplicate.push(features[0].clone());
        assert!(junction_candidates(&b,&g,&duplicate).is_empty());
        let mut wrong=labels.clone();wrong.insert(seam,Unknown);
        g.set_dihedrals(&wrong,DihedralSource::Occt);
        assert!(junction_candidates(&b,&g,&features).is_empty());
        g.set_dihedrals(&labels,DihedralSource::Legacy);
        assert!(junction_candidates(&b,&g,&features).is_empty());
    }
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
    fn keyseat_host_reconciliation_requires_exact_native_source(){
        let (mut b,g,c)=fixture(Kind::Pocket);
        let radius=20_f64.sqrt();
        b.faces.iter_mut().find(|f|f.id==TopologyId(6)).unwrap().surface=
            SurfaceGeometry::Cylinder{origin:Point3([2.,0.,-1.]),axis:Direction3([0.,1.,0.]),radius};
        let mut g2=BrepAag::index(&b).unwrap();g2.set_dihedrals(g.dihedrals(),DihedralSource::Occt);
        let rec=keyseat_candidates(&b,&g2,&[c],1.,0);
        assert_eq!(rec.len(),1);
        let mut wall=rec[0].clone();
        wall.family="native_shaft_wall".into();
        wall.defining_faces=rec[0].host_faces.clone();
        wall.defining_face_indices=rec[0].host_face_indices.clone();
        wall.record=serde_json::json!({"backend":"OCCT","diameter_mm":2.*radius,"tolerance_mm":1e-7});
        let mut result=rec.clone();
        reconcile_keyseat_hosts(&g2,&mut result,&[wall.clone()],3);
        assert_eq!(result[0].record["external_material_verified"].as_bool(),Some(true));
        assert_eq!(result[0].evidence_index,3);
        wall.family="native_bore_wall".into();
        let mut result=rec.clone();
        reconcile_keyseat_hosts(&g2,&mut result,&[wall.clone()],0);
        assert!(result.is_empty());
        wall.defining_faces=vec![TopologyId(14)];
        let mut result=rec;
        reconcile_keyseat_hosts(&g2,&mut result,&[wall],0);
        assert_eq!(result[0].record["external_material_verified"].as_bool(),Some(false));
    }
    #[test]
    fn keyseat_flat_end_requires_physical_arc_and_concave_corner(){
        let (mut b,g,c)=fixture(Kind::Pocket);
        let radius=20_f64.sqrt();
        b.faces.iter_mut().find(|f|f.id==TopologyId(6)).unwrap().surface=
            SurfaceGeometry::Cylinder{origin:Point3([2.,0.,-1.]),axis:Direction3([0.,1.,0.]),radius};
        let mut native=BrepAag::index(&b).unwrap();native.set_dihedrals(g.dihedrals(),DihedralSource::Occt);
        let (host,top,_,_)=keyseat(&b,&native,&c).unwrap();
        assert!(keyseat_flat_ends(&b,&native,&c,host,top).is_empty());
        for (end,y) in [(4,0.),(5,8.)]{
            let id=native.shared_edges(TopologyId(end),host)[0];
            let edge=b.edges.iter_mut().find(|e|e.id==id).unwrap();
            edge.curve=CurveGeometry::Circle{center:Point3([2.,y,-1.]),axis:Direction3([0.,1.,0.]),radius, ref_dir: None};
            edge.range.start=0.;edge.range.end=2.*(2./radius).asin();
        }
        let mut native=BrepAag::index(&b).unwrap();native.set_dihedrals(g.dihedrals(),DihedralSource::Occt);
        assert_eq!(keyseat_flat_ends(&b,&native,&c,host,top),vec![TopologyId(4),TopologyId(5)]);
        let mut labels=native.dihedrals().clone();
        labels.insert(native.shared_edges(TopologyId(2),TopologyId(4))[0],EdgeAdjacencyKind::Convex);
        native.set_dihedrals(&labels,DihedralSource::Occt);
        assert_eq!(keyseat_flat_ends(&b,&native,&c,host,top),vec![TopologyId(5)]);
    }
    #[test]
    fn centered_axial_keyseat_checks_cylinder_and_radial_symmetry(){
        let (mut b,g,c)=fixture(Kind::Pocket);
        assert!(keyseat(&b,&g,&c).is_none());
        // Synthetic carrier fixture isolates the two generator contacts.
        // End faces are deliberately not claimed as verified.
        b.faces.iter_mut().find(|f|f.id==TopologyId(6)).unwrap().surface=
            SurfaceGeometry::Cylinder{origin:Point3([2.,0.,-1.]),axis:Direction3([0.,1.,0.]),radius:20_f64.sqrt()};
        let mut native=BrepAag::index(&b).unwrap();native.set_dihedrals(g.dihedrals(),DihedralSource::Occt);
        let rec=keyseat_candidates(&b,&native,&[c.clone()],1.,0);
        assert_eq!(rec.len(),1);
        assert_eq!(rec[0].record["width_mm"].as_f64(),Some(4.));
        assert_eq!(rec[0].record["external_material_verified"].as_bool(),Some(false));
        b.faces.iter_mut().find(|f|f.id==TopologyId(6)).unwrap().surface=
            SurfaceGeometry::Cylinder{origin:Point3([1.,0.,-1.]),axis:Direction3([0.,1.,0.]),radius:20_f64.sqrt()};
        let mut bad=BrepAag::index(&b).unwrap();bad.set_dihedrals(g.dihedrals(),DihedralSource::Occt);
        assert!(keyseat_candidates(&b,&bad,&[c],1.,0).is_empty());
    }
    #[test]
    fn triangle_pocket_uses_real_cycle_and_rejects_wrong_corner(){
        let mut b=Builder::new();let n=[0.,0.,1.];
        let tri=|z|vec![[0,0,z],[4,0,z],[0,3,z]];
        b.face(1,n,&[tri(0)]);
        b.face(2,[0.,1.,0.],&[vec![[0,0,0],[4,0,0],[4,0,2],[0,0,2]]]);
        b.face(3,[0.6,0.8,0.],&[vec![[4,0,0],[0,3,0],[0,3,2],[4,0,2]]]);
        b.face(4,[1.,0.,0.],&[vec![[0,3,0],[0,0,0],[0,0,2],[0,3,2]]]);
        b.face(6,n,&[xy(-2,6,-2,6,2),tri(2)]);
        b.face(10,[1.,0.,0.],&[yz(-2,-2,6,-2,2)]);
        b.face(11,[1.,0.,0.],&[yz(6,-2,6,-2,2)]);
        b.face(12,[0.,1.,0.],&[xz(-2,-2,6,-2,2)]);
        b.face(13,[0.,1.,0.],&[xz(6,-2,6,-2,2)]);
        b.face(14,n,&[xy(-2,6,-2,6,-2)]);
        let b=b.finish();let mut g=BrepAag::index(&b).unwrap();
        let mut labels=g.edges().iter().map(|(&id,e)|(id,
            if e.faces.iter().all(|f|f.0<=4){EdgeAdjacencyKind::Concave}else{EdgeAdjacencyKind::Convex})).collect::<BTreeMap<_,_>>();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let r=records(&b,&g,&[],2.,7);
        assert_eq!(r.len(),1);assert_eq!(r[0].family,"native_convex_polygon_pocket");
        assert_eq!(r[0].evidence_index,7);
        assert_eq!(r[0].record["depth_mm"].as_f64(),Some(4.));
        assert_eq!(r[0].record["floor_area_mm2"].as_f64(),Some(24.));
        labels.insert(g.shared_edges(TopologyId(2),TopologyId(3))[0],EdgeAdjacencyKind::Convex);
        g.set_dihedrals(&labels,DihedralSource::Occt);
        assert!(records(&b,&g,&[],1.,0).is_empty());
    }
    #[test]
    fn nonconvex_pockets_and_bosses_preserve_signed_corner_and_source_roles(){
        use crate::machining::feature_instances::{build,Family};
        use EdgeAdjacencyKind::{Concave,Convex};
        let profiles=[
            (vec![[0,0],[6,0],[6,2],[2,2],[2,6],[0,6]],vec![[2,2]],20.),
            (vec![[0,0],[6,0],[6,6],[4,6],[4,2],[2,2],[2,6],[0,6]],vec![[4,2],[2,2]],28.),
            (vec![[0,0],[6,0],[6,4],[0,4]],Vec::new(),24.),
        ];
        for (profile,reflex_points,area) in profiles{
            for raised in [false,true]{
                if reflex_points.is_empty()&&!raised{continue;} // rectangle has its own recess rule
                for reverse in [false,true]{
                    let mut ring=profile.clone();if reverse{ring.reverse();}
                    let count=ring.len();let cap_z=if raised{3}else{0};let host_z=if raised{0}else{3};
                    let points=|z|ring.iter().map(|p|[p[0],p[1],z]).collect::<Vec<_>>();
                    let mut b=Builder::new();
                    let normal=if reverse{[0.,0.,-1.]}else{[0.,0.,1.]};
                    b.face(1,normal,&[points(cap_z)]);
                    for i in 0..count{
                        let p=ring[i];let q=ring[(i+1)%count];
                        let n=unit([f64::from(q[1]-p[1]),f64::from(p[0]-q[0]),0.]).unwrap();
                        b.face(2+i as u64,n,&[vec![[p[0],p[1],cap_z],[q[0],q[1],cap_z],
                            [q[0],q[1],host_z],[p[0],p[1],host_z]]]);
                    }
                    b.face(80,[0.,0.,1.],&[xy(-2,8,-2,8,host_z),points(host_z)]);
                    b.face(81,[1.,0.,0.],&[yz(-2,-2,8,-2,host_z)]);
                    b.face(82,[1.,0.,0.],&[yz(8,-2,8,-2,host_z)]);
                    b.face(83,[0.,1.,0.],&[xz(-2,-2,8,-2,host_z)]);
                    b.face(84,[0.,1.,0.],&[xz(8,-2,8,-2,host_z)]);
                    b.face(85,[0.,0.,1.],&[xy(-2,8,-2,8,-2)]);
                    let b=b.finish();let mut g=BrepAag::index(&b).unwrap();
                    assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
                    let cap_kind=if raised{Convex}else{Concave};
                    let host_kind=if raised{Concave}else{Convex};
                    let mut labels:BTreeMap<_,_>=g.edges().keys().map(|&id|(id,Convex)).collect();
                    for i in 0..count{
                        let wall=TopologyId(2+i as u64);
                        let prev=TopologyId(2+((i+count-1)%count) as u64);
                        labels.insert(g.shared_edges(wall,TopologyId(1))[0],cap_kind);
                        labels.insert(g.shared_edges(wall,TopologyId(80))[0],host_kind);
                        labels.insert(g.shared_edges(wall,prev)[0],if reflex_points.contains(&ring[i]){host_kind}else{cap_kind});
                    }
                    g.set_dihedrals(&labels,DihedralSource::Occt);
                    let family=if raised{"native_polygon_boss_candidate"}else{"native_nonconvex_polygon_pocket"};
                    let rr=records(&b,&g,&[],2.,11);
                    let hits:Vec<_>=rr.iter().filter(|r|r.defining_faces==[TopologyId(1)]).collect();
                    assert_eq!(hits.len(),1);
                    let hit=hits[0];
                    assert_eq!(hit.family,family);
                    assert_eq!(hit.record["reflex_corner_count"].as_u64(),Some(reflex_points.len() as u64));
                    assert_eq!(hit.record[if raised{"height_mm"}else{"depth_mm"}].as_f64(),Some(6.));
                    assert_eq!(hit.record[if raised{"cap_area_mm2"}else{"floor_area_mm2"}].as_f64(),Some(area*4.));
                    let inv=build(&g,&[hit.clone()],&[],2.,100);
                    assert_eq!(inv.instances.len(),1);
                    assert_eq!(inv.instances[0].key.family,if raised{Family::PolygonBossCandidate}else{Family::NonconvexPolygonPocket});
                    assert_eq!(inv.instances[0].key.bottom,if raised{vec![]}else{vec![TopologyId(1)]});
                    let mut forged=hit.clone();
                    forged.record["reflex_corner_count"]=serde_json::json!(reflex_points.len()+1);
                    assert!(build(&g,&[forged],&[],2.,100).instances.is_empty());
                    let corner=reflex_points.first().and_then(|p|ring.iter().position(|q|q==p)).unwrap_or(0);
                    let a=TopologyId(2+corner as u64);let c=TopologyId(2+((corner+count-1)%count) as u64);
                    let edge=g.shared_edges(a,c)[0];
                    let bad=if labels[&edge]==Concave{Convex}else{Concave};
                    labels.insert(edge,bad);g.set_dihedrals(&labels,DihedralSource::Occt);
                    assert!(polygon(&b,&g,TopologyId(1),raised).is_none());
                    assert!(build(&g,&[hit.clone()],&[],2.,100).instances.is_empty());
                }
            }
        }
    }
    #[test]
    fn perforated_pocket_retains_outer_boundary_and_rejects_unverified_hole_end(){
        use crate::machining::feature_instances::{build,Family};
        use EdgeAdjacencyKind::{Concave,Convex};
        let mut builder=Builder::new();
        let ring=|z|vec![[7,5,z],[5,7,z],[3,5,z],[5,3,z]];
        builder.face(1,[0.,0.,1.],&[xy(0,10,0,10,0),ring(0)]);
        builder.face(2,[1.,0.,0.],&[yz(0,0,10,0,4)]);
        builder.face(3,[1.,0.,0.],&[yz(10,0,10,0,4)]);
        builder.face(4,[0.,1.,0.],&[xz(0,0,10,0,4)]);
        builder.face(5,[0.,1.,0.],&[xz(10,0,10,0,4)]);
        builder.face(6,[0.,0.,1.],&[xy(-2,12,-2,12,4),xy(0,10,0,10,4)]);
        builder.face(10,[1.,0.,0.],&[yz(-2,-2,12,-3,4)]);
        builder.face(11,[1.,0.,0.],&[yz(12,-2,12,-3,4)]);
        builder.face(12,[0.,1.,0.],&[xz(-2,-2,12,-3,4)]);
        builder.face(13,[0.,1.,0.],&[xz(12,-2,12,-3,4)]);
        builder.face(14,[0.,0.,1.],&[xy(-2,12,-2,12,-3),ring(-3)]);
        builder.face(20,[1.,0.,0.],&[vec![[7,5,0],[5,7,0],[5,7,-3],[7,5,-3]]]);
        let mut b=builder.finish();
        let mut rims=Vec::new();
        for (id,z) in [(1,0.),(14,-3.)]{
            let wid=b.faces.iter().find(|f|f.id==TopologyId(id)).unwrap().wires[1];
            let wire=b.wires.iter_mut().find(|w|w.id==wid).unwrap();
            let edge=wire.edges[0];wire.edges=vec![edge];rims.push(edge);
            let edge=b.edges.iter_mut().find(|e|e.id==edge).unwrap();
            edge.vertices.truncate(1);edge.is_closed=true;
            edge.curve=CurveGeometry::Circle{center:Point3([5.,5.,z]),axis:Direction3([0.,0.,1.]),radius:2., ref_dir: None};
            edge.range=ParameterRange{start:0.,end:std::f64::consts::TAU};
        }
        let cylinder=b.faces.iter_mut().find(|f|f.id==TopologyId(20)).unwrap();
        cylinder.surface=SurfaceGeometry::Cylinder{origin:Point3([5.,5.,0.]),axis:Direction3([0.,0.,1.]),radius:2.};
        b.wires.iter_mut().find(|w|w.id==cylinder.wires[0]).unwrap().edges=rims.clone();
        let mut g=BrepAag::index(&b).unwrap();
        let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|(id,
            if (e.faces.contains(&TopologyId(1))&&!rims.contains(&id))||e.faces.iter().all(|f|(2..=5).contains(&f.0)){Concave}else{Convex})).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let bore=SupportingEvidenceRecord{evidence_index:0,family_record_index:0,family:"native_bore_wall".into(),
            record:serde_json::json!({"diameter_mm":4.,"axial_span_mm":3.,"axis":[0.,0.,1.],
                "center_mm":[5.,5.,-1.5],"end_conditions":["open","open"],"interior_clear_sampled":true}),
            defining_face_indices:vec![g.face_index(TopologyId(20)).unwrap()],defining_faces:vec![TopologyId(20)],
            constituent_face_indices:Vec::new(),host_face_indices:Vec::new(),constituent_faces:Vec::new(),host_faces:Vec::new(),
            instance_face_group_indices:Vec::new(),instance_face_groups:Vec::new()};
        let records=perforated_pocket_records(&b,&g,&[bore.clone()],1.,1);
        assert_eq!(records.len(),1);
        let r=&records[0];assert_eq!(r.record["opening_count"].as_u64(),Some(1));
        assert!((r.record["floor_area_mm2"].as_f64().unwrap()-(100.-4.*std::f64::consts::PI)).abs()<1e-6);
        let inv=build(&g,&records,&[],1.,100);
        assert_eq!(inv.instances.len(),1);
        assert_eq!(inv.instances[0].key.family,Family::PerforatedPocketCandidate);
        assert_eq!(inv.instances[0].key.bottom,vec![TopologyId(1)]);
        let mut bad=r.clone();bad.record["openings"][0]["rim_edge_id"]=serde_json::json!(999);
        assert!(build(&g,&[bad],&[],1.,100).instances.is_empty());
        let mut bad=bore.clone();bad.record["end_conditions"][1]=serde_json::json!("flat_cap");
        assert!(perforated_pocket_records(&b,&g,&[bad],1.,0).is_empty());
        assert!(perforated_pocket_records(&b,&g,&[],1.,0).is_empty());
        let mut bad=labels.clone();bad.insert(rims[0],Concave);
        g.set_dihedrals(&bad,DihedralSource::Occt);
        assert!(perforated_pocket_records(&b,&g,&[bore],1.,0).is_empty());
    }
    #[test]
    fn mixed_pocket_keeps_island_child_and_bore_ownership_separate(){
        use crate::machining::feature_instances::{build,Family};
        use EdgeAdjacencyKind::{Concave,Convex};
        let mut builder=Builder::new();
        let ring=|z|vec![[7,5,z],[5,7,z],[3,5,z],[5,3,z]];
        builder.face(1,[0.,0.,1.],&[xy(0,10,0,10,0),ring(0),xy(1,2,1,2,0),xy(8,9,8,9,0)]);
        builder.face(2,[1.,0.,0.],&[yz(0,0,10,0,4)]);
        builder.face(3,[1.,0.,0.],&[yz(10,0,10,0,4)]);
        builder.face(4,[0.,1.,0.],&[xz(0,0,10,0,4)]);
        builder.face(5,[0.,1.,0.],&[xz(10,0,10,0,4)]);
        builder.face(6,[0.,0.,1.],&[xy(-2,12,-2,12,4),xy(0,10,0,10,4)]);
        builder.face(10,[1.,0.,0.],&[yz(-2,-2,12,-3,4)]);
        builder.face(11,[1.,0.,0.],&[yz(12,-2,12,-3,4)]);
        builder.face(12,[0.,1.,0.],&[xz(-2,-2,12,-3,4)]);
        builder.face(13,[0.,1.,0.],&[xz(12,-2,12,-3,4)]);
        builder.face(14,[0.,0.,1.],&[xy(-2,12,-2,12,-3),ring(-3)]);
        builder.face(20,[1.,0.,0.],&[vec![[7,5,0],[5,7,0],[5,7,-3],[7,5,-3]]]);
        for (id,x0,x1,y0,y1,z) in [(30,1,2,1,2,2),(40,8,9,8,9,-2)]{
            builder.face(id,[0.,0.,1.],&[xy(x0,x1,y0,y1,z)]);
            let lo=z.min(0);let hi=z.max(0);
            builder.face(id+1,[1.,0.,0.],&[yz(x0,y0,y1,lo,hi)]);
            builder.face(id+2,[1.,0.,0.],&[yz(x1,y0,y1,lo,hi)]);
            builder.face(id+3,[0.,1.,0.],&[xz(y0,x0,x1,lo,hi)]);
            builder.face(id+4,[0.,1.,0.],&[xz(y1,x0,x1,lo,hi)]);
        }
        let mut b=builder.finish();
        let mut rims=Vec::new();
        for (id,z) in [(1,0.),(14,-3.)]{
            let wid=b.faces.iter().find(|f|f.id==TopologyId(id)).unwrap().wires[1];
            let wire=b.wires.iter_mut().find(|w|w.id==wid).unwrap();
            let edge=wire.edges[0];wire.edges=vec![edge];rims.push(edge);
            let edge=b.edges.iter_mut().find(|e|e.id==edge).unwrap();
            edge.vertices.truncate(1);edge.is_closed=true;
            edge.curve=CurveGeometry::Circle{center:Point3([5.,5.,z]),axis:Direction3([0.,0.,1.]),radius:2., ref_dir: None};
            edge.range=ParameterRange{start:0.,end:std::f64::consts::TAU};
        }
        let cylinder=b.faces.iter_mut().find(|f|f.id==TopologyId(20)).unwrap();
        cylinder.surface=SurfaceGeometry::Cylinder{origin:Point3([5.,5.,0.]),axis:Direction3([0.,0.,1.]),radius:2.};
        b.wires.iter_mut().find(|w|w.id==cylinder.wires[0]).unwrap().edges=rims.clone();
        let mut g=BrepAag::index(&b).unwrap();
        let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|(id,
            if e.faces.iter().all(|f|(1..=5).contains(&f.0))||
                (e.faces.contains(&TopologyId(1))&&e.faces.iter().any(|f|(31..=34).contains(&f.0)))||
                e.faces.iter().all(|f|(40..=44).contains(&f.0)){Concave}else{Convex})).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let bore=SupportingEvidenceRecord{evidence_index:0,family_record_index:0,family:"native_bore_wall".into(),
            record:serde_json::json!({"diameter_mm":4.,"axial_span_mm":3.,"axis":[0.,0.,1.],
                "center_mm":[5.,5.,-1.5],"end_conditions":["open","open"],"interior_clear_sampled":true}),
            defining_face_indices:vec![g.face_index(TopologyId(20)).unwrap()],defining_faces:vec![TopologyId(20)],
            constituent_face_indices:Vec::new(),host_face_indices:Vec::new(),constituent_faces:Vec::new(),host_faces:Vec::new(),
            instance_face_group_indices:Vec::new(),instance_face_groups:Vec::new()};
        let records=perforated_pocket_records(&b,&g,&[bore.clone()],1.,1);
        assert_eq!(records.len(),1);
        let r=&records[0];assert_eq!(r.record["opening_count"].as_u64(),Some(1));
        assert!((r.record["floor_area_mm2"].as_f64().unwrap()-(98.-4.*std::f64::consts::PI)).abs()<1e-6);
        let inv=build(&g,&records,&[],1.,100);
        assert_eq!(inv.instances.len(),1);
        assert_eq!(inv.instances[0].key.family,Family::MixedPocketCandidate);
        assert_eq!(inv.instances[0].key.bottom,vec![TopologyId(1)]);
        assert_eq!(r.record["branch_count"].as_u64(),Some(2));
        assert_eq!(r.constituent_faces.len(),14);
        assert_eq!(r.host_faces,vec![TopologyId(6),TopologyId(20)]);
        assert_eq!(r.record["branches"][0]["kind"],"island");
        assert_eq!(r.record["branches"][0]["relative_height_mm"].as_f64(),Some(2.));
        assert_eq!(r.record["branches"][1]["kind"],"child_pocket");
        assert_eq!(r.record["branches"][1]["relative_height_mm"].as_f64(),Some(-2.));
        let mut bad=r.clone();bad.record["branches"][0]["kind"]=serde_json::json!("child_pocket");
        assert!(build(&g,&[bad],&[],1.,100).instances.is_empty());
        let mut bad=r.clone();bad.record["openings"][0]["rim_edge_id"]=serde_json::json!(999);
        assert!(build(&g,&[bad],&[],1.,100).instances.is_empty());
        let mut bad=bore.clone();bad.record["end_conditions"][1]=serde_json::json!("flat_cap");
        assert!(perforated_pocket_records(&b,&g,&[bad],1.,0).is_empty());
        assert!(perforated_pocket_records(&b,&g,&[],1.,0).is_empty());
        let mut bad=labels.clone();
        bad.insert(g.shared_edges(TopologyId(30),TopologyId(31))[0],Concave);
        g.set_dihedrals(&bad,DihedralSource::Occt);
        assert!(perforated_pocket_records(&b,&g,&[bore.clone()],1.,0).is_empty());
        let mut bad=labels.clone();bad.insert(rims[0],Concave);
        g.set_dihedrals(&bad,DihedralSource::Occt);
        assert!(perforated_pocket_records(&b,&g,&[bore],1.,0).is_empty());
    }
    #[test]
    fn mixed_circle_clearance_rejects_crossing_containment_and_tangent_loops(){
        let p=[[0.,0.],[4.,0.],[4.,4.],[0.,4.]];
        assert!(circle_clear_polygon([6.,2.],1.,&p,1e-7));
        assert!(!circle_clear_polygon([5.,2.],1.,&p,1e-7));
        assert!(!circle_clear_polygon([5.,2.],1.1,&p,1e-7));
        assert!(!circle_clear_polygon([2.,2.],0.5,&p,1e-7));
        assert!(!circle_clear_polygon([5.,5.],8.,&p,1e-7));
        assert!(circle_clear_polygon([5.,5.],1.3,&p,1e-7));
    }
    #[test]
    fn nested_pockets_require_each_child_to_be_closed_and_below_parent_floor(){
        use crate::machining::feature_instances::{build,Family,RelationKind};
        use EdgeAdjacencyKind::{Concave,Convex,Unknown};
        let mut builder=Builder::new();
        builder.face(1,[0.,0.,1.],&[xy(0,12,0,10,0),xy(2,4,2,5,0),xy(7,10,4,7,0)]);
        builder.face(2,[1.,0.,0.],&[yz(0,0,10,0,5)]);
        builder.face(3,[1.,0.,0.],&[yz(12,0,10,0,5)]);
        builder.face(4,[0.,1.,0.],&[xz(0,0,12,0,5)]);
        builder.face(5,[0.,1.,0.],&[xz(10,0,12,0,5)]);
        builder.face(6,[0.,0.,1.],&[xy(-2,14,-2,12,5),xy(0,12,0,10,5)]);
        for (id,x0,x1,y0,y1,z) in [(20,2,4,2,5,-2),(30,7,10,4,7,-3)]{
            builder.face(id,[0.,0.,1.],&[xy(x0,x1,y0,y1,z)]);
            builder.face(id+1,[1.,0.,0.],&[yz(x0,y0,y1,z,0)]);
            builder.face(id+2,[1.,0.,0.],&[yz(x1,y0,y1,z,0)]);
            builder.face(id+3,[0.,1.,0.],&[xz(y0,x0,x1,z,0)]);
            builder.face(id+4,[0.,1.,0.],&[xz(y1,x0,x1,z,0)]);
        }
        builder.face(10,[1.,0.,0.],&[yz(-2,-2,12,-6,5)]);
        builder.face(11,[1.,0.,0.],&[yz(14,-2,12,-6,5)]);
        builder.face(12,[0.,1.,0.],&[xz(-2,-2,14,-6,5)]);
        builder.face(13,[0.,1.,0.],&[xz(12,-2,14,-6,5)]);
        builder.face(14,[0.,0.,1.],&[xy(-2,14,-2,12,-6)]);
        let b=builder.finish();let mut g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|{
            let kind=if e.faces.iter().all(|f|(1..=5).contains(&f.0))||
                e.faces.iter().all(|f|(20..=24).contains(&f.0))||
                e.faces.iter().all(|f|(30..=34).contains(&f.0)){Concave}else{Convex};
            (id,kind)
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let rr=records(&b,&g,&[],2.,11);
        let parents:Vec<_>=rr.iter().filter(|r|r.family=="native_nested_pocket_candidate").collect();
        assert_eq!(parents.len(),1);
        let parent=parents[0];
        assert_eq!(parent.defining_faces,vec![TopologyId(1)]);
        assert_eq!(parent.host_faces,vec![TopologyId(6)]);
        assert_eq!(parent.constituent_faces.len(),14);
        assert_eq!(parent.record["child_count"].as_u64(),Some(2));
        assert_eq!(parent.record["depth_mm"].as_f64(),Some(10.));
        assert_eq!(parent.record["floor_area_mm2"].as_f64(),Some(420.));
        let children=parent.record["children"].as_array().unwrap();
        assert_eq!(children[0]["additional_depth_mm"].as_f64(),Some(4.));
        assert_eq!(children[1]["additional_depth_mm"].as_f64(),Some(6.));
        let inv=build(&g,&rr,&[],2.,1000);
        let idx=inv.instances.iter().position(|v|v.key.family==Family::NestedPocketCandidate).unwrap();
        assert_eq!(inv.instances[idx].key.bottom,vec![TopologyId(1)]);
        // Independently certified child record is a component, not a conflict.
        let child=crate::machining::recess_seed::recess_floor_candidates(&b,&g,
            crate::topology::aag_rules::SearchLimits{work:100_000,matches:1000}).unwrap();
        let rr=records(&b,&g,&child,2.,0);
        let inv=build(&g,&rr,&child,2.,1000);
        let idx=inv.instances.iter().position(|v|v.key.family==Family::NestedPocketCandidate).unwrap();
        assert!(inv.relations.iter().any(|r|r.a==idx&&r.kind==RelationKind::Contains&&
            inv.instances[r.b].key.family==Family::RectangularPocket));
        let mut forged=parent.clone();
        forged.record["children"][0]["mouth_edge_ids"]=serde_json::json!([1,2,3,4]);
        assert!(build(&g,&[forged],&[],2.,100).instances.is_empty());
        let mut forged=parent.clone();
        forged.record["children"][0]["additional_depth_mm"]=serde_json::json!(-1.);
        assert!(build(&g,&[forged],&[],2.,100).instances.is_empty());
        let mut wrong=labels.clone();
        wrong.insert(g.shared_edges(TopologyId(20),TopologyId(21))[0],Unknown);
        g.set_dihedrals(&wrong,DihedralSource::Occt);
        assert!(nested_pocket_records(&b,&g,1.,0).is_empty());
        assert!(build(&g,&[parent.clone()],&[],2.,100).instances.is_empty());
    }

    #[test]
    fn island_pocket_owns_every_inner_loop_and_contains_its_bosses(){
        use crate::machining::feature_instances::{build,Family,RelationKind};
        use EdgeAdjacencyKind::{Concave,Convex};
        // Two separated islands of unequal height on the same pocket floor.
        let mut builder=Builder::new();
        builder.face(1,[0.,0.,1.],&[xy(0,12,0,10,0),xy(2,4,2,5,0),xy(7,10,4,7,0)]);
        builder.face(2,[1.,0.,0.],&[yz(0,0,10,0,5)]);
        builder.face(3,[1.,0.,0.],&[yz(12,0,10,0,5)]);
        builder.face(4,[0.,1.,0.],&[xz(0,0,12,0,5)]);
        builder.face(5,[0.,1.,0.],&[xz(10,0,12,0,5)]);
        builder.face(6,[0.,0.,1.],&[xy(-2,14,-2,12,5),xy(0,12,0,10,5)]);
        for (id,x0,x1,y0,y1,z) in [(20,2,4,2,5,2),(30,7,10,4,7,3)]{
            builder.face(id,[0.,0.,1.],&[xy(x0,x1,y0,y1,z)]);
            builder.face(id+1,[1.,0.,0.],&[yz(x0,y0,y1,0,z)]);
            builder.face(id+2,[1.,0.,0.],&[yz(x1,y0,y1,0,z)]);
            builder.face(id+3,[0.,1.,0.],&[xz(y0,x0,x1,0,z)]);
            builder.face(id+4,[0.,1.,0.],&[xz(y1,x0,x1,0,z)]);
        }
        builder.face(10,[1.,0.,0.],&[yz(-2,-2,12,-2,5)]);
        builder.face(11,[1.,0.,0.],&[yz(14,-2,12,-2,5)]);
        builder.face(12,[0.,1.,0.],&[xz(-2,-2,14,-2,5)]);
        builder.face(13,[0.,1.,0.],&[xz(12,-2,14,-2,5)]);
        builder.face(14,[0.,0.,1.],&[xy(-2,14,-2,12,-2)]);
        let b=builder.finish();let mut g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|{
            let kind=if e.faces.contains(&TopologyId(1))||e.faces.iter().all(|f|(2..=5).contains(&f.0)){
                Concave
            }else{Convex};
            (id,kind)
        }).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let rr=records(&b,&g,&[],2.,11);
        let parents:Vec<_>=rr.iter().filter(|r|r.family=="native_island_pocket_candidate").collect();
        assert_eq!(parents.len(),1);
        let parent=parents[0];
        assert_eq!(parent.defining_faces,vec![TopologyId(1)]);
        assert_eq!(parent.host_faces,vec![TopologyId(6)]);
        assert_eq!(parent.constituent_faces.len(),14);
        assert_eq!(parent.record["island_count"].as_u64(),Some(2));
        assert_eq!(parent.record["floor_area_mm2"].as_f64(),Some(420.));
        assert_eq!(parent.record["depth_mm"].as_f64(),Some(10.));
        let heights:Vec<_>=parent.record["islands"].as_array().unwrap().iter()
            .map(|v|v["height_mm"].as_f64().unwrap()).collect();
        assert_eq!(heights,vec![4.,6.]);
        let inventory=build(&g,&rr,&[],2.,1000);
        let idx=inventory.instances.iter().position(|v|v.key.family==Family::IslandPocketCandidate).unwrap();
        assert_eq!(inventory.instances[idx].key.bottom,vec![TopologyId(1)]);
        assert_eq!(inventory.relations.iter().filter(|r|r.a==idx&&r.kind==RelationKind::Contains&&
            inventory.instances[r.b].key.family==Family::PolygonBossCandidate).count(),2);
        let mut forged=parent.clone();forged.record["islands"][0]["base_rim_ids"]=serde_json::json!([1,2,3,4]);
        assert!(build(&g,&[forged],&[],2.,100).instances.is_empty());
        let mut forged=parent.clone();forged.record["islands"][0]["height_mm"]=serde_json::json!(10.);
        assert!(build(&g,&[forged],&[],2.,100).instances.is_empty());
        // Lost cap polarity leaves the other island intact, but the
        // parent must not claim a complete multiply trimmed floor.
        let mut wrong=labels.clone();
        wrong.insert(g.shared_edges(TopologyId(20),TopologyId(21))[0],Concave);
        g.set_dihedrals(&wrong,DihedralSource::Occt);
        assert!(records(&b,&g,&[],1.,0).iter().all(|r|r.family!="native_island_pocket_candidate"));
        assert!(build(&g,&[parent.clone()],&[],2.,100).instances.is_empty());
        let mut wrong=b.clone();
        wrong.faces.iter_mut().find(|f|f.id==TopologyId(1)).unwrap().wire_roles[2]=WireRole::Outer;
        if let Ok(mut bad_g)=BrepAag::index(&wrong){
            bad_g.set_dihedrals(&labels,DihedralSource::Occt);
            assert!(records(&wrong,&bad_g,&[],1.,0).iter().all(|r|r.family!="native_island_pocket_candidate"));
        }
    }
    #[test]
    fn island_charts_reject_touch_overlap_and_nested_loops(){
        let outer=[[0.,0.],[10.,0.],[10.,10.],[0.,10.]];
        let a=[[2.,2.],[4.,2.],[4.,4.],[2.,4.]];
        let b=[[4.,2.],[6.,2.],[6.,4.],[4.,4.]];
        let c=[[3.,3.],[5.,3.],[5.,5.],[3.,5.]];
        let d=[[2.5,2.5],[3.5,2.5],[3.5,3.5],[2.5,3.5]];
        assert!(a.iter().all(|&p|inside_chart(p,&outer))&&charts_disjoint(&a,&outer,1e-7));
        assert!(!charts_disjoint(&a,&b,1e-7));
        assert!(!charts_disjoint(&a,&c,1e-7));
        assert!(charts_disjoint(&a,&d,1e-7)&&inside_chart(d[0],&a));
    }
    #[test]
    fn cross_footprint_requires_all_four_arms_and_exact_union_boundary(){
        let mut cross=[[2.,0.],[4.,0.],[4.,2.],[8.,2.],[8.,5.],[4.,5.],
            [4.,7.],[2.,7.],[2.,5.],[0.,5.],[0.,2.],[2.,2.]];
        let expected=Some([[7.,2.],[8.,3.]]);
        assert_eq!(cross_footprint(&cross,1e-7),expected);
        cross.reverse();
        assert_eq!(cross_footprint(&cross,1e-7),expected);
        let rotated=cross.map(|p|[-p[1]+10.,p[0]+20.]);
        assert_eq!(cross_footprint(&rotated,1e-7),expected);
        let mut bad=cross;bad[0][0]+=0.2;
        assert!(cross_footprint(&bad,1e-7).is_none());
        assert!(cross_footprint(&cross[..11],1e-7).is_none());
        let mut crossed=cross;crossed.swap(2,8);
        assert!(cross_footprint(&crossed,1e-7).is_none());
    }
    #[test]
    fn multilevel_steps_validate_ordered_heights_and_reject_reversing_sections(){
        use crate::machining::feature_instances::{build,Family};
        use EdgeAdjacencyKind::{Concave,Convex,Unknown};
        for (section,expected) in [
            (vec![[0,0],[12,0],[12,6],[8,6],[8,4],[4,4],[4,2],[0,2]],Some(3usize)),
            (vec![[0,0],[12,0],[12,8],[9,8],[9,5],[6,5],[6,3],[3,3],[3,2],[0,2]],Some(4)),
            (vec![[0,0],[12,0],[12,6],[8,6],[8,2],[4,2],[4,5],[0,5]],None),
        ]{
            for reverse in [false,true]{
                let mut ring=section.clone();if reverse{ring.reverse();}
                let n=ring.len();
                let mut builder=Builder::new();
                for (id,y) in [(1,0),(2,7)]{
                    builder.face(id,if reverse{[0.,-1.,0.]}else{[0.,1.,0.]},
                        &[ring.iter().map(|p|[p[0],y,p[1]]).collect()]);
                }
                for i in 0..n{
                    let p=ring[i];let q=ring[(i+1)%n];
                    let normal=unit([f64::from(q[1]-p[1]),0.,f64::from(p[0]-q[0])]).unwrap();
                    builder.face(10+i as u64,normal,
                        &[vec![[p[0],0,p[1]],[q[0],0,q[1]],[q[0],7,q[1]],[p[0],7,p[1]]]]);
                }
                let b=builder.finish();let mut g=BrepAag::index(&b).unwrap();
                assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
                let signed_area=(0..n).map(|i|ring[i][0]*ring[(i+1)%n][1]-ring[i][1]*ring[(i+1)%n][0]).sum::<i32>();
                let mut labels:BTreeMap<_,_>=g.edges().keys().map(|&id|(id,Convex)).collect();
                for i in 0..n{
                    let p=ring[(i+n-1)%n];let q=ring[i];let r=ring[(i+1)%n];
                    let turn=(q[0]-p[0])*(r[1]-q[1])-(q[1]-p[1])*(r[0]-q[0]);
                    if turn*signed_area<0{
                        let e=g.shared_edges(TopologyId(10+i as u64),TopologyId(10+((i+n-1)%n) as u64))[0];
                        labels.insert(e,Concave);
                    }
                }
                g.set_dihedrals(&labels,DihedralSource::Occt);
                let records=multilevel_step_records(&b,&g,2.,3);
                let Some(levels)=expected else{assert!(records.is_empty());continue;};
                assert!(!records.is_empty());
                assert!(records.iter().all(|r|r.record["level_count"].as_u64()==Some(levels as u64)));
                let datum=if reverse{TopologyId(10+(n-2) as u64)}else{TopologyId(10)};
                let hit=records.iter().find(|r|r.host_faces[0]==datum).expect("physical bottom datum");
                let heights=if levels==3{vec![4.,8.,12.]}else{vec![4.,6.,10.,16.]};
                assert_eq!(hit.record["terrace_heights_mm"],serde_json::json!(heights));
                assert_eq!(hit.record["span_mm"].as_f64(),Some(14.));
                let inv=build(&g,&records,&[],2.,1000);
                assert_eq!(inv.instances.len(),records.len());
                assert!(inv.instances.iter().all(|v|v.key.family==Family::MultilevelStepCandidate&&v.key.bottom.is_empty()));
                let mut bad=hit.clone();bad.record["step_heights_mm"][0]=serde_json::json!(999.);
                assert!(build(&g,&[bad],&[],2.,100).instances.is_empty());
                let e=g.shared_edges(hit.defining_faces[0],hit.constituent_faces[0])[0];
                let mut wrong=labels.clone();wrong.insert(e,Unknown);
                g.set_dihedrals(&wrong,DihedralSource::Occt);
                assert!(multilevel_step_records(&b,&g,1.,0).is_empty());
                assert!(build(&g,&[hit.clone()],&[],2.,100).instances.is_empty());
            }
        }
    }
    #[test]
    fn straight_rib_is_not_a_through_slot_and_keeps_native_caps(){
        use crate::machining::feature_instances::{build,Family};
        use EdgeAdjacencyKind::{Concave,Convex,Unknown};
        for raised in [true,false]{
            for reverse in [false,true]{
                let mut section=if raised{
                    vec![[0,0],[10,0],[10,2],[6,2],[6,5],[4,5],[4,2],[0,2]]
                }else{
                    vec![[0,0],[10,0],[10,5],[6,5],[6,2],[4,2],[4,5],[0,5]]
                };
                let reflex=[[6,2],[4,2]];
                if reverse{section.reverse();}
                let mut builder=Builder::new();
                for (id,y) in [(1,0),(2,8)]{
                    builder.face(id,if reverse{[0.,-1.,0.]}else{[0.,1.,0.]},
                        &[section.iter().map(|p|[p[0],y,p[1]]).collect()]);
                }
                for i in 0..8{
                    let p=section[i];let q=section[(i+1)%8];
                    let n=unit([f64::from(q[1]-p[1]),0.,f64::from(p[0]-q[0])]).unwrap();
                    builder.face(10+i as u64,n,
                        &[vec![[p[0],0,p[1]],[q[0],0,q[1]],[q[0],8,q[1]],[p[0],8,p[1]]]]);
                }
                let b=builder.finish();let mut g=BrepAag::index(&b).unwrap();
                assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
                let mut labels:BTreeMap<_,_>=g.edges().keys().map(|&id|(id,Convex)).collect();
                for i in 0..8{
                    if reflex.contains(&section[i]){
                        let e=g.shared_edges(TopologyId(10+i as u64),TopologyId(10+((i+7)%8) as u64))[0];
                        labels.insert(e,Concave);
                    }
                }
                g.set_dihedrals(&labels,DihedralSource::Occt);
                let r=straight_rib_records(&b,&g,2.,7);
                if !raised{assert!(r.is_empty());continue;}
                assert_eq!(r.len(),1);
                let hit=&r[0];
                assert_eq!(hit.evidence_index,7);
                assert_eq!(hit.record["width_mm"].as_f64(),Some(4.));
                assert_eq!(hit.record["span_mm"].as_f64(),Some(16.));
                assert_eq!(hit.record["height_mm"].as_f64(),Some(6.));
                assert_eq!(hit.host_faces[2..],[TopologyId(1),TopologyId(2)]);
                let inv=build(&g,&r,&[],2.,100);
                assert_eq!(inv.instances.len(),1);
                assert_eq!(inv.instances[0].key.family,Family::StraightRibCandidate);
                assert!(inv.instances[0].key.bottom.is_empty());
                let mut forged=hit.clone();
                forged.record["end_cap_ids"]=serde_json::json!([1,999]);
                assert!(build(&g,&[forged],&[],2.,100).instances.is_empty());
                let shoulder=g.shared_edges(hit.constituent_faces[0],hit.host_faces[0])[0];
                let mut wrong=labels.clone();wrong.insert(shoulder,Convex);
                g.set_dihedrals(&wrong,DihedralSource::Occt);
                assert!(straight_rib_records(&b,&g,1.,0).is_empty());
                assert!(build(&g,&r,&[],1.,100).instances.is_empty());
                let edge=g.shared_edges(hit.defining_faces[0],TopologyId(2))[0];
                let mut wrong=labels.clone();wrong.insert(edge,Unknown);
                g.set_dihedrals(&wrong,DihedralSource::Occt);
                assert!(straight_rib_records(&b,&g,1.,0).is_empty());
                let mut bad=b.clone();
                bad.faces.iter_mut().find(|f|f.id==TopologyId(2)).unwrap().surface=
                    SurfaceGeometry::Plane{origin:Point3([0.,9.,0.]),normal:Direction3([0.,1.,0.])};
                let mut bad_g=BrepAag::index(&bad).unwrap();
                bad_g.set_dihedrals(&labels,DihedralSource::Occt);
                assert!(straight_rib_records(&bad,&bad_g,1.,0).is_empty());
            }
        }
    }
    #[test]
    fn open_step_uses_complete_prismatic_section_and_rejects_missing_exterior_evidence(){
        use crate::machining::feature_instances::{build,Family,RelationKind};
        use EdgeAdjacencyKind::{Concave,Convex,Unknown};
        let section=[[0,0],[6,0],[6,4],[3,4],[3,2],[0,2]];
        let mut b=Builder::new();
        for (id,y) in [(1,0),(2,8)]{
            b.face(id,[0.,1.,0.],&[section.iter().map(|p|[p[0],y,p[1]]).collect()]);
        }
        for i in 0..section.len(){
            let p=section[i];let q=section[(i+1)%section.len()];
            b.face(10+i as u64,unit([f64::from(q[1]-p[1]),0.,f64::from(p[0]-q[0])]).unwrap(),
                &[vec![[p[0],0,p[1]],[q[0],0,q[1]],[q[0],8,q[1]],[p[0],8,p[1]]]]);
        }
        let b=b.finish();let mut g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let corner=g.shared_edges(TopologyId(13),TopologyId(14))[0];
        let labels:BTreeMap<_,_>=g.edges().keys().map(|&id|(id,if id==corner{Concave}else{Convex})).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let r=open_step_records(&b,&g,1.,5);
        assert_eq!(r.len(),2); // two possible datum interpretations
        assert!(r.iter().all(|r|r.record["span_mm"].as_f64()==Some(8.)));
        let inv=build(&g,&r,&[],1.,100);
        assert_eq!(inv.instances.len(),2);
        assert!(inv.instances.iter().all(|v|v.key.family==Family::OpenStepCandidate));
        assert_eq!(inv.relations.len(),1);
        assert_eq!(inv.relations[0].kind,RelationKind::UnresolvedOverlap);
        let mut invalid=r[0].clone();invalid.record["end_cap_ids"]=serde_json::json!([1,999]);
        assert!(build(&g,&[invalid],&[],1.,100).instances.is_empty());
        let mut wrong=labels.clone();
        wrong.insert(g.shared_edges(TopologyId(1),TopologyId(13))[0],Unknown);
        g.set_dihedrals(&wrong,DihedralSource::Occt);
        assert!(open_step_records(&b,&g,1.,0).is_empty());
        let mut wrong=b.clone();
        wrong.faces.iter_mut().find(|f|f.id==TopologyId(1)).unwrap().surface=
            SurfaceGeometry::Plane{origin:Point3([0.,1.,0.]),normal:Direction3([0.,1.,0.])};
        let mut wrong_g=BrepAag::index(&wrong).unwrap();
        wrong_g.set_dihedrals(&labels,DihedralSource::Occt);
        assert!(open_step_records(&wrong,&wrong_g,1.,0).is_empty());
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
