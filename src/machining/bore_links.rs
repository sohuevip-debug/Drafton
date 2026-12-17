//! Conservative continuation and intersection hypotheses for inward cylinder walls.
//! Never synthesize missing faces, end conditions or machining volumes.
use std::collections::{BTreeMap,BTreeSet};
use cad_ir::topology::{BRepTopology,CurveGeometry,TopologyId};
use crate::topology::{EdgeAdjacencyKind,brep_aag::{AnalyticSurface,BrepAag,DihedralSource,EdgeTopology}};
use super::feature_instances::{Family,Instance,Inventory};
use super::planar_recess::{sub,dot,cross,norm,unit};

#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum BoreLinkKind{SmoothContinuation,TransverseContact,InterruptedContinuation}
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct BoreLink{
    pub a:usize,pub b:usize,pub kind:BoreLinkKind,
    pub through:Option<usize>,pub edges:Vec<TopologyId>,
}
#[derive(Clone,Copy)]
struct Wall{
    id:TopologyId,solid:TopologyId,origin:[f64;3],axis:[f64;3],radius:f64,
    center:[f64;3],span:f64,tol:f64,partial:bool,
}
fn number(v:&serde_json::Value,key:&str)->Option<f64>{
    v.get(key)?.as_f64().filter(|x|x.is_finite()&&*x>0.)
}
fn vector(v:&serde_json::Value,key:&str)->Option<[f64;3]>{
    let a=v.get(key)?.as_array()?;
    if a.len()!=3{return None;}
    let p=[a[0].as_f64()?,a[1].as_f64()?,a[2].as_f64()?];
    p.iter().all(|x|x.is_finite()).then_some(p)
}
fn wall(g:&BrepAag,v:&Instance,scale:f64)->Option<Wall>{
    let partial=v.key.family==Family::PartialBoreWallCandidate;
    if v.inconsistent_duplicate||(!partial&&v.key.family!=Family::BoreWall)||
        v.key.defining.len()!=1||!v.key.constituent.is_empty()||!v.key.hosts.is_empty(){return None;}
    let id=v.key.defining[0];let node=g.nodes().get(&id)?;
    let AnalyticSurface::Cylinder{origin,axis,radius}=node.analytic? else{return None;};
    if !node.closed_solid||node.solids.as_slice()!=[v.key.solid]||node.shells.len()!=1||
        g.has_ambiguous_boundary(id){return None;}
    let p=&v.parameters;
    let tol=(number(p,"tolerance_mm")?/scale).max(node.tolerance).max(1e-8);
    let diameter=number(p,if partial{"carrier_diameter_mm"}else{"diameter_mm"})?/scale;
    let span=number(p,if partial{"axial_bounds_span_mm"}else{"axial_span_mm"})?/scale;
    let center=vector(p,"center_mm")?.map(|x|x/scale);
    let measured_axis=unit(vector(p,"axis")?)?;
    if !tol.is_finite()||!span.is_finite()||!diameter.is_finite()||radius<=200.*tol||span<=200.*tol||
        (diameter-2.*radius).abs()>8.*tol||norm(cross(axis,measured_axis))>1e-6||
        norm(cross(sub(center,origin),axis))>4.*tol{return None;}
    Some(Wall{id,solid:v.key.solid,origin,axis,radius,center,span,tol,partial})
}
fn same_carrier(a:Wall,b:Wall)->bool{
    let t=4.*a.tol.max(b.tol);
    a.solid==b.solid&&a.id!=b.id&&norm(cross(a.axis,b.axis))<=1e-6&&
        (a.radius-b.radius).abs()<=t&&norm(cross(sub(b.origin,a.origin),a.axis))<=t
}
fn on_wall(w:Wall,p:[f64;3],t:f64)->bool{
    let d=sub(p,w.origin);
    p.iter().all(|x|x.is_finite())&&(norm(cross(d,w.axis))-w.radius).abs()<=t&&
        dot(sub(p,w.center),w.axis).abs()<=w.span*0.5+t
}
fn interval(w:Wall,anchor:Wall)->[f64;2]{
    let z=dot(sub(w.center,anchor.origin),anchor.axis);
    [z-w.span*0.5,z+w.span*0.5]
}
// Source curve endpoints are independently checked on both carriers.
// For a nonanalytic intersection curve, the OCCT native dihedral is
// sampled evidence only: no exact interior curve reconstruction is claimed.
fn contact_edges(b:&BRepTopology,g:&BrepAag,a:Wall,c:Wall,kind:EdgeAdjacencyKind)->Option<Vec<TopologyId>>{
    let es=g.shared_edges(a.id,c.id);
    if es.is_empty()||es.len()>64{return None;}
    for &id in es{
        let attr=g.edges().get(&id)?;let e=g.edge(b,id)?;
        if attr.topology!=EdgeTopology::Manifold||g.dihedrals().get(&id)!=Some(&kind)||
            !e.tolerance.is_finite()||e.tolerance<0.||
            !e.range.start.is_finite()||!e.range.end.is_finite()||e.range.end<=e.range.start{return None;}
        let t=4.*a.tol.max(c.tol).max(e.tolerance);
        if t>=a.radius.min(c.radius)*0.02{return None;}
        if e.vertices.is_empty(){
            // A vertex-free full circle is accepted only for a verified
            // coaxial smooth seam, never for a transverse intersection.
            let CurveGeometry::Circle{center,axis,radius}=&e.curve else{return None;};
            if kind!=EdgeAdjacencyKind::Smooth||!attr.analytic_valid||!e.is_closed||
                (e.range.end-e.range.start-std::f64::consts::TAU).abs()>1e-6||
                (radius-a.radius).abs()>t||norm(cross(unit(axis.0)?,a.axis))>1e-6||
                norm(cross(sub(center.0,a.origin),a.axis))>t||
                norm(cross(sub(center.0,c.origin),c.axis))>t||
                [a,c].iter().any(|w|dot(sub(center.0,w.center),w.axis).abs()>w.span*0.5+t){return None;}
        }else{
            if e.vertices.len()>2{return None;}
            for &v in &e.vertices{
                let v=g.vertex(b,v)?;
                if !v.tolerance.is_finite()||v.tolerance<0.||v.tolerance>t||
                    !on_wall(a,v.point.0,t)||!on_wall(c,v.point.0,t){return None;}
            }
            if kind==EdgeAdjacencyKind::Smooth&&!attr.analytic_valid{return None;}
            if kind!=EdgeAdjacencyKind::Smooth&&
                !matches!(&e.curve,CurveGeometry::Line{..}|CurveGeometry::Circle{..}|CurveGeometry::Ellipse{..}|CurveGeometry::BSpline(_)){return None;}
        }
    }
    Some(es.to_vec())
}
fn transverse(a:Wall,b:Wall)->bool{
    if a.solid!=b.solid||a.id==b.id||(!a.partial&&!b.partial){return false;}
    let n=cross(a.axis,b.axis);let s=norm(n);
    if !s.is_finite()||s<=1e-4{return false;}
    // Infinite axes must pass within the sum of the two radii. The
    // actual native common edge and finite wall bounds are checked separately.
    let distance=dot(sub(b.origin,a.origin),n).abs()/s;
    distance.is_finite()&&distance<a.radius+b.radius
}
fn interrupted(a:Wall,b:Wall,c:Wall)->bool{
    if !same_carrier(a,b)||!a.partial||!b.partial||!c.partial||
        !transverse(a,c)||dot(a.axis,c.axis).abs()>1e-6{return false;}
    let t=4.*a.tol.max(b.tol).max(c.tol);
    // Only near-perpendicular cutters in this first batch. A real gap
    // must straddle the cutter axis station and fit its radial envelope.
    let mut spans=[interval(a,a),interval(b,a)];
    spans.sort_by(|a,b|a[0].total_cmp(&b[0]));
    let station=dot(sub(c.origin,a.origin),a.axis);
    let gap=spans[1][0]-spans[0][1];
    gap>t&&station>=spans[0][1]-t&&station<=spans[1][0]+t&&
        spans[0][1]>=station-c.radius-t&&spans[1][0]<=station+c.radius+t
}
pub fn recognize(b:&BRepTopology,g:&BrepAag,inventory:&Inventory,scale:f64,limit:usize)->Option<Vec<BoreLink>>{
    if g.source()!=DihedralSource::Occt{return Some(Vec::new());}
    if !scale.is_finite()||scale<=0.{return None;}
    let mut walls=BTreeMap::<TopologyId,(usize,Wall)>::new();
    let mut duplicates=BTreeSet::new();
    for (i,v) in inventory.instances.iter().enumerate(){
        if let Some(w)=wall(g,v,scale){
            if walls.insert(w.id,(i,w)).is_some(){duplicates.insert(w.id);}
        }
    }
    for id in duplicates{walls.remove(&id);}
    let mut work=0usize;let mut out=Vec::new();
    let mut cutters=BTreeMap::<TopologyId,Vec<(usize,Wall,Vec<TopologyId>)>>::new();
    for (&id,&(i,a)) in &walls{
        for &other in g.neighbours().get(&id).into_iter().flat_map(|n|n.keys()){
            if other<=id{continue;}
            let Some(&(j,c))=walls.get(&other)else{continue;};
            if work>=limit{return None;}work+=1;
            if !a.partial&&!c.partial{continue;}
            let (lo,hi)=(i.min(j),i.max(j));
            if same_carrier(a,c){
                let x=interval(a,a);let y=interval(c,a);
                if x[1]+4.*a.tol.max(c.tol)<y[0]||y[1]+4.*a.tol.max(c.tol)<x[0]{continue;}
                if let Some(edges)=contact_edges(b,g,a,c,EdgeAdjacencyKind::Smooth){
                    out.push(BoreLink{a:lo,b:hi,kind:BoreLinkKind::SmoothContinuation,through:None,edges});
                }
            }else if transverse(a,c){
                if let Some(edges)=contact_edges(b,g,a,c,EdgeAdjacencyKind::Convex){
                    out.push(BoreLink{a:lo,b:hi,kind:BoreLinkKind::TransverseContact,through:None,edges:edges.clone()});
                    cutters.entry(a.id).or_default().push((j,c,edges.clone()));
                    cutters.entry(c.id).or_default().push((i,a,edges));
                }
            }
        }
    }
    for (id,rows) in cutters{
        let &(cut,carrier)=walls.get(&id)?;
        for (i,(a,wa,ea)) in rows.iter().enumerate(){
            for (c,wc,ec) in &rows[i+1..]{
                if work>=limit{return None;}work+=1;
                if !interrupted(*wa,*wc,carrier)||g.touches(wa.id,wc.id)||
                    ea.iter().any(|e|ec.contains(e)){continue;}
                let edges=ea.iter().chain(ec).copied().collect::<BTreeSet<_>>().into_iter().collect();
                out.push(BoreLink{a:(*a).min(*c),b:(*a).max(*c),kind:BoreLinkKind::InterruptedContinuation,through:Some(cut),edges});
            }
        }
    }
    out.sort_by_key(|r|(r.a,r.b,r.kind,r.through));
    Some(out)
}

#[cfg(test)]
mod tests{
    use super::*;
    fn w(id:u64,origin:[f64;3],axis:[f64;3],radius:f64,center:[f64;3],span:f64)->Wall{
        Wall{id:TopologyId(id),solid:TopologyId(91),origin,axis,radius,center,span,tol:1e-7,partial:true}
    }
    #[test]
    fn interruption_requires_same_carrier_and_bounded_transverse_gap(){
        let a=w(1,[0.;3],[0.,0.,1.],3.,[0.,0.,-5.],6.);
        let b=w(2,[0.,0.,10.],[0.,0.,-1.],3.,[0.,0.,5.],6.);
        let c=w(3,[0.;3],[1.,0.,0.],2.,[0.;3],20.);
        assert!(same_carrier(a,b)&&interrupted(a,b,c));
        let mut bad=b;bad.origin[0]=1.;assert!(!interrupted(a,bad,c));
        let mut bad=b;bad.radius=4.;assert!(!interrupted(a,bad,c));
        let mut bad=b;bad.center[2]=9.;assert!(!interrupted(a,bad,c));
        let mut bad=c;bad.origin[2]=5.;assert!(!interrupted(a,b,bad));
        let mut bad=c;bad.solid=TopologyId(99);assert!(!interrupted(a,b,bad));
        let mut bad=c;bad.partial=false;assert!(!interrupted(a,b,bad));
        let mut bad=b;bad.center[2]=0.;assert!(!interrupted(a,bad,c));
    }
}
