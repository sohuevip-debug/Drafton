//! Native machining seed rule: planar floor and opposing side walls.
use std::collections::BTreeSet;
use cad_ir::topology::{TopologyId,BRepTopology,CurveGeometry};
use crate::topology::brep_aag::{BrepAag,SurfaceKind,CurveKind,DihedralSource,AnalyticSurface};
use crate::topology::EdgeAdjacencyKind;
use crate::topology::aag_rules::{NodeRule,PairRule,LinkRule,Pattern,SearchLimits,SearchError,find_matches};

/// First production rule: a planar floor and two opposing parallel wall
/// carriers, each joined to the floor by a concave, straight, manifold rim.
/// This is a local recess hypothesis, not a complete slot or pocket.
#[derive(Clone,Debug,PartialEq)]
pub struct RecessFloorCandidate{
    pub floor:TopologyId,
    pub walls:[TopologyId;2],
    pub rims:[TopologyId;2],
    pub width:f64,
    pub common_length:f64,
}
pub fn recess_floor_candidates(brep:&BRepTopology,g:&BrepAag,limits:SearchLimits)
    ->Result<Vec<RecessFloorCandidate>,SearchError>{
    if g.source()!=DihedralSource::Occt{return Ok(Vec::new());}
    let wall=NodeRule{surface:Some(SurfaceKind::Plane),analytic:true,closed_solid:true,
        clean_boundary:true,simple_trim:true,min_degree:1};
    let floor=NodeRule{min_degree:2,..wall};
    let concave=|roles|PairRule{roles,link:LinkRule::AllDihedral(EdgeAdjacencyKind::Concave),
        curve:Some(CurveKind::Line),shared_min:1,shared_max:1};
    let pattern=Pattern{nodes:vec![floor,wall,wall],pairs:vec![concave([0,1]),concave([0,2]),
        PairRule{roles:[1,2],link:LinkRule::NoContact,curve:None,shared_min:0,shared_max:0}],
        same_solid:true,induced:true};
    let matches=find_matches(g,&pattern,None,limits)?;
    let mut out=Vec::new();
    let mut seen=BTreeSet::new();
    for candidate in matches{
        let floor=candidate.faces[0];
        let mut walls=[candidate.faces[1],candidate.faces[2]];walls.sort_unstable();
        if !seen.insert((floor,walls)){continue;}
        if let Some(verified)=verify_recess_floor(brep,g,floor,walls){out.push(verified);}
    }
    out.sort_by_key(|c|(c.floor,c.walls));
    Ok(out)
}
fn dot(a:[f64;3],b:[f64;3])->f64{a[0]*b[0]+a[1]*b[1]+a[2]*b[2]}
fn sub(a:[f64;3],b:[f64;3])->[f64;3]{std::array::from_fn(|i|a[i]-b[i])}
fn norm(v:[f64;3])->f64{v[0].hypot(v[1]).hypot(v[2])}
fn unit(v:[f64;3])->Option<[f64;3]>{let n=norm(v);(n.is_finite()&&n>1.0e-14).then(||v.map(|x|x/n))}
fn cross(a:[f64;3],b:[f64;3])->[f64;3]{
    [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]
}
#[derive(Clone,Copy)]
struct Plane{origin:[f64;3],normal:[f64;3]}
fn plane(g:&BrepAag,id:TopologyId)->Option<Plane>{
    match g.nodes().get(&id)?.analytic?{
        AnalyticSurface::Plane{origin,normal}=>Some(Plane{origin,normal}),
        _=>None
    }
}
fn on_plane(p:[f64;3],a:Plane,tol:f64)->bool{
    p.iter().all(|v|v.is_finite())&&dot(sub(p,a.origin),a.normal).abs()<=tol
}
fn section(floor:Plane,a:Plane,b:Plane,tol:f64)->Option<(f64,[f64;3])>{
    if !tol.is_finite()||tol<=0.0||norm(cross(a.normal,b.normal))>1.0e-6||
        dot(floor.normal,a.normal).abs()>1.0e-6||dot(floor.normal,b.normal).abs()>1.0e-6{return None;}
    let width=dot(sub(b.origin,a.origin),a.normal).abs();
    if !width.is_finite()||width<=tol*100.0{return None;}
    Some((width,unit(cross(floor.normal,a.normal))?))
}
fn rim_span(brep:&BRepTopology,g:&BrepAag,id:TopologyId,floor:Plane,wall:Plane,
    direction:[f64;3],tol:f64)->Option<[f64;2]>{
    let edge=g.edge(brep,id)?;
    if edge.is_closed||edge.vertices.len()!=2||edge.vertices[0]==edge.vertices[1]||
        !edge.tolerance.is_finite()||edge.tolerance<0.0||edge.tolerance>tol||
        !edge.range.start.is_finite()||!edge.range.end.is_finite()||edge.range.end<=edge.range.start{return None;}
    let CurveGeometry::Line{origin,direction:line}=&edge.curve else{return None;};
    let axis=unit(line.0)?;
    if origin.0.iter().any(|v|!v.is_finite())||norm(cross(axis,direction))>1.0e-6{return None;}
    let a=g.vertex(brep,edge.vertices[0])?;
    let b=g.vertex(brep,edge.vertices[1])?;
    let p=a.point.0;let q=b.point.0;
    for vertex in [a,b]{
        if !vertex.tolerance.is_finite()||vertex.tolerance<0.0||vertex.tolerance>tol||
            !on_plane(vertex.point.0,floor,tol)||!on_plane(vertex.point.0,wall,tol)||
            norm(cross(sub(vertex.point.0,origin.0),axis))>tol{return None;}
    }
    let length=norm(sub(p,q));
    if !length.is_finite()||norm(cross(sub(q,p),direction))>tol||length<=tol*100.0||
        ((edge.range.end-edge.range.start)-length).abs()>tol{return None;}
    // Work relative to the floor's origin, avoiding absolute world projections.
    let a=dot(sub(p,floor.origin),direction);let b=dot(sub(q,floor.origin),direction);
    if !a.is_finite()||!b.is_finite(){return None;}
    Some([a.min(b),a.max(b)])
}
fn matching_span(a:[f64;2],b:[f64;2],tol:f64)->Option<f64>{
    if !tol.is_finite()||tol<=0.0||a.iter().chain(b.iter()).any(|v|!v.is_finite())||a[0]>=a[1]||b[0]>=b[1]||
        (a[0]-b[0]).abs()>tol||(a[1]-b[1]).abs()>tol{return None;}
    let length=a[1].min(b[1])-a[0].max(b[0]);
    (length.is_finite()&&length>tol*100.0).then_some(length)
}
fn verify_recess_floor(brep:&BRepTopology,g:&BrepAag,id:TopologyId,walls:[TopologyId;2])->Option<RecessFloorCandidate>{
    let f=plane(g,id)?;let a=plane(g,walls[0])?;let b=plane(g,walls[1])?;
    let r=g.shared_edges(id,walls[0]);let s=g.shared_edges(id,walls[1]);
    if r.len()!=1||s.len()!=1||r[0]==s[0]{return None;}
    let rims=[r[0],s[0]];
    let mut tol=1.0e-8_f64;
    for face in [id,walls[0],walls[1]]{
        let t=g.nodes().get(&face)?.tolerance;if !t.is_finite()||t<0.0{return None;}tol=tol.max(t);
    }
    for edge in rims{
        let e=g.edge(brep,edge)?;
        if !e.tolerance.is_finite()||e.tolerance<0.0{return None;}tol=tol.max(e.tolerance);
        for &v in &e.vertices{
            let t=g.vertex(brep,v)?.tolerance;if !t.is_finite()||t<0.0{return None;}tol=tol.max(t);
        }
    }
    tol*=4.0;
    let (width,direction)=section(f,a,b,tol)?;
    let first=rim_span(brep,g,rims[0],f,a,direction,tol)?;
    let second=rim_span(brep,g,rims[1],f,b,direction,tol)?;
    let common_length=matching_span(first,second,tol)?;
    // Reject poorly resolved seeds before they enter downstream slot/pocket rules.
    if tol>=width.min(common_length)*0.005{return None;}
    Some(RecessFloorCandidate{floor:id,walls,rims,width,common_length})
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn recess_section_requires_parallel_distinct_walls_and_matching_rims(){
        let floor=Plane{origin:[0.0;3],normal:[0.0,0.0,1.0]};
        let a=Plane{origin:[0.0;3],normal:[1.0,0.0,0.0]};
        let b=Plane{origin:[4.0,0.0,0.0],normal:[-1.0,0.0,0.0]};
        let (width,d)=section(floor,a,b,1.0e-6).unwrap();
        assert_eq!(width,4.0);assert_eq!(d,[0.0,1.0,0.0]);
        assert!(section(floor,a,a,1.0e-6).is_none());
        assert!(section(floor,a,Plane{normal:[0.0,1.0,0.0],..b},1.0e-6).is_none());
        assert_eq!(matching_span([0.0,8.0],[0.0,8.0],1.0e-6),Some(8.0));
        assert!(matching_span([0.0,8.0],[1.0,8.0],1.0e-6).is_none());
        assert!(matching_span([0.0,8.0],[8.0,16.0],1.0e-6).is_none());
    }
}
