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
        v.key.defining.len()!=1||!v.key.hosts.is_empty()||
        (partial&&!v.key.constituent.is_empty())||
        (!partial&&v.key.constituent!=v.key.bottom)||v.key.bottom.len()>1{return None;}
    let id=v.key.defining[0];let node=g.nodes().get(&id)?;
    let AnalyticSurface::Cylinder{origin,axis,radius}=node.analytic? else{return None;};
    if !node.closed_solid||node.solids.as_slice()!=[v.key.solid]||node.shells.len()!=1||
        g.has_ambiguous_boundary(id){return None;}
    if let Some(&bottom)=v.key.bottom.first(){
        if partial||!g.nodes().get(&bottom).is_some_and(|n|n.closed_solid&&n.solids==node.solids&&n.shells==node.shells&&matches!(n.analytic,Some(AnalyticSurface::Plane{..}))){
            return None;
        }
        let rims=g.shared_edges(id,bottom);
        if rims.len()!=1||g.face_edges(bottom)!=rims||
            !g.edges().get(&rims[0]).is_some_and(|e|e.topology==EdgeTopology::Manifold&&e.closed&&e.analytic_valid)||
            g.dihedrals().get(&rims[0])!=Some(&EdgeAdjacencyKind::Concave){return None;}
    }
    if !node.tolerance.is_finite()||node.tolerance<0.0{return None;}
    let p=&v.parameters;
    let tol=(number(p,"tolerance_mm")?/scale).max(node.tolerance).max(1e-8);
    let diameter=number(p,if partial{"carrier_diameter_mm"}else{"diameter_mm"})?/scale;
    let span=number(p,if partial{"axial_bounds_span_mm"}else{"axial_span_mm"})?/scale;
    let center=vector(p,"center_mm")?.map(|x|x/scale);
    let measured_axis=unit(vector(p,"axis")?)?;
    if !tol.is_finite()||!span.is_finite()||!diameter.is_finite()||!radius.is_finite()||
        center.iter().any(|x|!x.is_finite())||radius<=200.*tol||span<=200.*tol||
        (diameter-2.*radius).abs()>8.*tol||norm(cross(axis,measured_axis))>1e-6||
        norm(cross(sub(center,origin),axis))>4.*tol{return None;}
    Some(Wall{id,solid:v.key.solid,origin,axis,radius,center,span,tol,partial})
}
fn same_carrier(a:Wall,b:Wall)->bool{
    let t=4.*a.tol.max(b.tol);
    a.solid==b.solid&&a.id!=b.id&&norm(cross(a.axis,b.axis))<=1e-6&&
        (a.radius-b.radius).abs()<=t&&[a,b].iter().all(|w|{
            let other=if w.id==a.id{b}else{a};
            [-0.5,0.5].into_iter().all(|sign|{
                let p=std::array::from_fn(|i|w.center[i]+sign*w.span*w.axis[i]);
                norm(cross(sub(p,other.origin),other.axis))<=t
            })
        })
}
fn on_wall(w:Wall,p:[f64;3],t:f64)->bool{
    let d=sub(p,w.origin);
    p.iter().all(|x|x.is_finite())&&(norm(cross(d,w.axis))-w.radius).abs()<=t&&
        dot(sub(p,w.center),w.axis).abs()<=w.span*0.5+t
}
fn interval(w:Wall,anchor:Wall)->[f64;2]{
    let z=dot(sub(w.center,anchor.origin),anchor.axis);
    let half=w.span*0.5*dot(w.axis,anchor.axis).abs();
    [z-half,z+half]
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
            let CurveGeometry::Circle{center,axis,radius, ..}=&e.curve else{return None;};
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
            if kind==EdgeAdjacencyKind::Smooth{
                if !attr.analytic_valid{return None;}
                match &e.curve{
                    CurveGeometry::Line{origin,direction}=>{
                        let d=unit(direction.0)?;
                        if e.vertices.len()!=2||e.is_closed||norm(cross(d,a.axis))>1e-6||
                            norm(cross(d,c.axis))>1e-6{return None;}
                        let p=g.vertex(b,e.vertices[0])?.point.0;
                        let q=g.vertex(b,e.vertices[1])?.point.0;
                        if norm(sub(p,q))<=100.*t||
                            (norm(sub(p,q))-(e.range.end-e.range.start)).abs()>t||
                            [p,q].iter().any(|p|norm(cross(sub(*p,origin.0),d))>t){return None;}
                    }
                    CurveGeometry::Circle{center,axis,radius, ..}=>{
                        let d=unit(axis.0)?;
                        if (radius-a.radius).abs()>t||(radius-c.radius).abs()>t||
                            norm(cross(d,a.axis))>1e-6||norm(cross(d,c.axis))>1e-6||
                            norm(cross(sub(center.0,a.origin),a.axis))>t||
                            norm(cross(sub(center.0,c.origin),c.axis))>t||
                            e.range.end-e.range.start>std::f64::consts::TAU+1e-6{return None;}
                        for &v in &e.vertices{
                            let p=g.vertex(b,v)?.point.0;
                            if dot(sub(p,center.0),d).abs()>t||(norm(sub(p,center.0))-radius).abs()>t{return None;}
                        }
                    }
                    _=>return None,
                }
            }
            if kind!=EdgeAdjacencyKind::Smooth&&
                !matches!(&e.curve,CurveGeometry::Line{..}|CurveGeometry::Circle{..}|CurveGeometry::Ellipse{..}|CurveGeometry::BSpline(_)){return None;}
        }
    }
    Some(es.to_vec())
}
// Closest axial stations, relative to the measured finite wall centers.
// Using arbitrary analytic carrier origins would make this translation
// along the axis dependent.
fn transverse_stations(a:Wall,b:Wall)->Option<(f64,f64,f64,f64)>{
    let n=cross(a.axis,b.axis);let sin=norm(n);
    if !sin.is_finite()||sin<=1e-4||(norm(a.axis)-1.0).abs()>1e-8||(norm(b.axis)-1.0).abs()>1e-8{return None;}
    let d=sub(b.center,a.center);
    let cos=dot(a.axis,b.axis);
    let aa=dot(d,a.axis);let bb=dot(d,b.axis);
    let u=(aa-cos*bb)/(sin*sin);
    let v=(cos*aa-bb)/(sin*sin);
    let distance=dot(d,n).abs()/sin;
    [u,v,distance,cos].iter().all(|x|x.is_finite()).then_some((u,v,distance,sin))
}
fn transverse(a:Wall,b:Wall)->bool{
    if a.solid!=b.solid||a.id==b.id||(!a.partial&&!b.partial){return false;}
    let Some((u,v,d,sin))=transverse_stations(a,b)else{return false;};
    let t=4.*a.tol.max(b.tol);
    let cos=dot(a.axis,b.axis).abs();
    // Necessary bounds for a point on both cylinder carriers: the radial
    // offsets can move the axial contact station, especially at oblique angles.
    // The actual shared native edge remains mandatory in contact_edges.
    d<a.radius+b.radius-t&&
        u.abs()<=a.span*0.5+(b.radius+a.radius*cos)/sin+t&&
        v.abs()<=b.span*0.5+(a.radius+b.radius*cos)/sin+t
}
fn interrupted(a:Wall,b:Wall,c:Wall)->bool{
    if !same_carrier(a,b)||!a.partial||!b.partial||!c.partial||
        !transverse(a,c)||dot(a.axis,c.axis).abs()>1e-6{return false;}
    let t=4.*a.tol.max(b.tol).max(c.tol);
    // Only near-perpendicular cutters in this first batch. A real gap
    // must straddle the cutter axis station and fit its radial envelope.
    let mut spans=[interval(a,a),interval(b,a)];
    spans.sort_by(|a,b|a[0].total_cmp(&b[0]));
    let Some((u,_,_,_))=transverse_stations(a,c)else{return false;};
    let station=dot(sub(a.center,a.origin),a.axis)+u;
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

// A bounded carrier group is a hypothesis over observed face IDs, not a
// reconstructed hole. Axial bounds union is not surface coverage.
#[derive(Clone,Debug)]
pub struct BoreGroup{
    pub members:Vec<usize>,pub witnesses:Vec<usize>,
    pub source_edges:Vec<TopologyId>,pub diameter_mm:f64,
    pub bounds_mm:Vec<[f64;2]>,pub gaps_mm:Vec<[f64;2]>,
}
// Group evidence is a second-stage consumer: a supplied edge list must
// describe exactly the real native adjacency, not just nonempty IDs.
fn exact_link_edges(g:&BrepAag,a:TopologyId,b:TopologyId,kind:EdgeAdjacencyKind,edges:&[TopologyId])->bool{
    let supplied:BTreeSet<_>=edges.iter().copied().collect();
    let actual=g.shared_edges(a,b);
    !actual.is_empty()&&supplied.len()==edges.len()&&supplied==actual.iter().copied().collect()&&
        actual.iter().all(|id|g.edges().get(id).is_some_and(|e|e.topology==EdgeTopology::Manifold&&
            e.faces.len()==2&&e.faces.contains(&a)&&e.faces.contains(&b))&&g.dihedrals().get(id)==Some(&kind))
}
pub fn groups(g:&BrepAag,inventory:&Inventory,scale:f64,limit:usize)->Option<Vec<BoreGroup>>{
    if !inventory.bore_links_complete||!scale.is_finite()||scale<=0.{return None;}
    if g.source()!=DihedralSource::Occt{return Some(Vec::new());}
    let mut adj=BTreeMap::<usize,BTreeSet<usize>>::new();
    let mut bridges=BTreeMap::<(usize,usize),Vec<&BoreLink>>::new();
    let mut transverse_links=BTreeMap::<(usize,usize),Vec<&BoreLink>>::new();
    let mut work=0usize;
    for r in &inventory.bore_links{
        if work>=limit{return None;}work+=1;
        if r.a>=r.b||r.b>=inventory.instances.len()||r.edges.is_empty()||r.edges.len()>128{return None;}
        if r.kind==BoreLinkKind::TransverseContact{
            if r.through.is_some(){return None;}
            transverse_links.entry((r.a,r.b)).or_default().push(r);
            continue;
        }
        adj.entry(r.a).or_default().insert(r.b);adj.entry(r.b).or_default().insert(r.a);
        bridges.entry((r.a,r.b)).or_default().push(r);
    }
    let mut seen=BTreeSet::new();let mut out=Vec::new();
    for &start in adj.keys(){
        if seen.contains(&start){continue;}
        let mut stack=vec![start];let mut members=BTreeSet::new();
        while let Some(i)=stack.pop(){
            if seen.insert(i){members.insert(i);stack.extend(adj[&i].iter().copied());}
        }
        if !(2..=64).contains(&members.len()){continue;}
        let ids:Vec<_>=members.iter().copied().collect();
        let Some(walls)=ids.iter().map(|&i|wall(g,&inventory.instances[i],scale)).collect::<Option<Vec<_>>>()else{continue;};
        let anchor=walls[0];let mut valid=true;let mut witnesses=BTreeSet::new();let mut edges=BTreeSet::new();
        let mut gap_witnesses=Vec::new();
        for (i,&a) in walls.iter().enumerate(){
            for (j,&b) in walls.iter().enumerate().skip(i+1){
                if work>=limit{return None;}work+=1;
                if !same_carrier(a,b){valid=false;break;}
                if let Some(rs)=bridges.get(&(ids[i],ids[j])){
                    if rs.len()!=1{valid=false;break;}
                    let r=rs[0];
                    match (r.kind,r.through){
                        (BoreLinkKind::SmoothContinuation,None)=>{
                            if !exact_link_edges(g,a.id,b.id,EdgeAdjacencyKind::Smooth,&r.edges){valid=false;break;}
                        },
                        (BoreLinkKind::InterruptedContinuation,Some(w))=>{
                            if w>=inventory.instances.len()||members.contains(&w){valid=false;break;}
                            let Some(c)=wall(g,&inventory.instances[w],scale)else{valid=false;break;};
                            if !interrupted(a,b,c)||g.touches(a.id,b.id){valid=false;break;}
                            let pair=|x:usize|(x.min(w),x.max(w));
                            let left=transverse_links.get(&pair(ids[i]));
                            let right=transverse_links.get(&pair(ids[j]));
                            let (Some(left),Some(right))=(left,right)else{valid=false;break;};
                            if left.len()!=1||right.len()!=1||
                                !exact_link_edges(g,a.id,c.id,EdgeAdjacencyKind::Convex,&left[0].edges)||
                                !exact_link_edges(g,b.id,c.id,EdgeAdjacencyKind::Convex,&right[0].edges)||
                                left[0].edges.iter().any(|e|right[0].edges.contains(e)){valid=false;break;}
                            let expected:BTreeSet<_>=left[0].edges.iter().chain(&right[0].edges).copied().collect();
                            let supplied:BTreeSet<_>=r.edges.iter().copied().collect();
                            if supplied.len()!=r.edges.len()||supplied!=expected{valid=false;break;}
                            witnesses.insert(w);
                            let mut spans=[interval(a,anchor),interval(b,anchor)];
                            spans.sort_by(|a,b|a[0].total_cmp(&b[0]));
                            gap_witnesses.push((w,[spans[0][1],spans[1][0]]));
                        }
                        _=>{valid=false;break;}
                    }
                    edges.extend(r.edges.iter().copied());
                }
            }
            if !valid{break;}
        }
        if !valid||edges.is_empty(){continue;}
        let mut spans:Vec<_>=walls.iter().map(|&w|interval(w,anchor)).collect();
        spans.sort_by(|a,b|a[0].total_cmp(&b[0]));
        let t=4.*walls.iter().map(|w|w.tol).fold(0.,f64::max);
        let origin=spans[0][0];
        let mut merged:Vec<[f64;2]>=Vec::new();
        for x in spans{
            if let Some(last)=merged.last_mut(){
                if x[0]<=last[1]+t{last[1]=last[1].max(x[1]);continue;}
            }
            merged.push(x);
        }
        // A witness must account for each actual gap in the union,
        // and multiple competing cutter identities leave it unresolved.
        let raw_gaps:Vec<_>=merged.windows(2).map(|p|[p[0][1],p[1][0]]).collect();
        if raw_gaps.iter().any(|gap|{
            let candidates:BTreeSet<_>=gap_witnesses.iter().filter(|(_,span)|span[0]<=gap[0]+t&&span[1]>=gap[1]-t)
                .map(|(id,_)|*id).collect();
            candidates.len()!=1
        })||gap_witnesses.iter().any(|(_,span)|!raw_gaps.iter().any(|gap|span[0]<=gap[0]+t&&span[1]>=gap[1]-t)){continue;}
        let gaps:Vec<_>=raw_gaps.iter().map(|p|[(p[0]-origin)*scale,(p[1]-origin)*scale]).collect();
        let bounds:Vec<_>=merged.iter().map(|p|[(p[0]-origin)*scale,(p[1]-origin)*scale]).collect();
        let diameter=2.*anchor.radius*scale;
        if !diameter.is_finite()||bounds.iter().chain(&gaps).flatten().any(|x|!x.is_finite()){continue;}
        out.push(BoreGroup{members:ids,witnesses:witnesses.into_iter().collect(),
            source_edges:edges.into_iter().collect(),diameter_mm:diameter,bounds_mm:bounds,gaps_mm:gaps});
    }
    Some(out)
}

#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum BoreRecessKind{FloorMouth,SideOpening}
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct BoreRecessContact{
    pub bore:usize,pub recess:usize,pub face:TopologyId,pub kind:BoreRecessKind,pub edges:Vec<TopologyId>,
}
fn recess_family(f:Family)->bool{
    use Family::*;
    matches!(f,OpenStraightSlot|BlindEndSlot|RectangularPocket|RoundedPocketCandidate|
        RoundedBlindEndSlotCandidate|ConvexPolygonPocket|NonconvexPolygonPocket|IslandPocketCandidate|PerforatedPocketCandidate|
        RoundedThroughSlotCandidate|FoldedRectangularPocketCandidate|ParallelWallRecess|AxialKeyseatCandidate|NestedPocketCandidate|MixedPocketCandidate)
}
// For a planar floor require a coaxial circular rim; for a planar wall
// require a true axial generator on a secant plane. Only native convex
// edges are accepted as an opening witness. A blind cap is not a mouth.
fn plane_contact(b:&BRepTopology,g:&BrepAag,w:Wall,face:TopologyId,floor:bool)->Option<Vec<TopologyId>>{
    let n=g.nodes().get(&face)?;
    let AnalyticSurface::Plane{origin,normal}=n.analytic? else{return None;};
    if !n.closed_solid||n.solids.as_slice()!=[w.solid]||n.shells!=g.nodes().get(&w.id)?.shells||
        g.has_ambiguous_boundary(face)||!n.tolerance.is_finite()||n.tolerance<0.{return None;}
    let es=g.shared_edges(w.id,face);
    if es.is_empty()||es.len()>64{return None;}
    for &id in es{
        let e=g.edge(b,id)?;let attr=g.edges().get(&id)?;
        if attr.topology!=EdgeTopology::Manifold||!attr.analytic_valid||
            g.dihedrals().get(&id)!=Some(&EdgeAdjacencyKind::Convex){return None;}
        let t=4.*w.tol.max(n.tolerance).max(e.tolerance);
        if !t.is_finite()||t>=w.radius*0.02{return None;}
        let span=e.range.end-e.range.start;
        if !span.is_finite()||span<=0.{return None;}
        let points=e.vertices.iter().map(|&id|{
            let v=g.vertex(b,id)?;
            if !v.tolerance.is_finite()||v.tolerance<0.||v.tolerance>t||
                !on_wall(w,v.point.0,t)||dot(sub(v.point.0,origin),normal).abs()>t{return None;}
            Some(v.point.0)
        }).collect::<Option<Vec<_>>>()?;
        if floor{
            let CurveGeometry::Circle{center,axis,radius, ..}=&e.curve else{return None;};
            if norm(cross(normal,w.axis))>1e-6||norm(cross(unit(axis.0)?,w.axis))>1e-6||
                (radius-w.radius).abs()>t||norm(cross(sub(center.0,w.origin),w.axis))>t||
                dot(sub(center.0,origin),normal).abs()>t||
                dot(sub(center.0,w.center),w.axis).abs()>w.span*0.5+t||
                span>std::f64::consts::TAU+1e-6||span*w.radius<=100.*t{return None;}
            if e.is_closed{
                if points.len()>1||(span-std::f64::consts::TAU).abs()>1e-6{return None;}
            }else{
                if points.len()!=2||e.vertices[0]==e.vertices[1]{return None;}
                // Endpoint chord must agree with the actual minor/major
                // parameter sweep; do not replace the arc by its chord.
                let expected=2.*w.radius*(span*0.5).sin().abs();
                if expected<=100.*t||(norm(sub(points[0],points[1]))-expected).abs()>t{return None;}
            }
            if points.iter().any(|&p|dot(sub(p,center.0),w.axis).abs()>t||(norm(sub(p,center.0))-radius).abs()>t){return None;}
        }else{
            let CurveGeometry::Line{origin:line,direction}=&e.curve else{return None;};
            let d=unit(direction.0)?;
            if dot(normal,w.axis).abs()>1e-6||norm(cross(d,w.axis))>1e-6||
                dot(sub(w.center,origin),normal).abs()>=w.radius-100.*t||
                e.is_closed||points.len()!=2||e.vertices[0]==e.vertices[1]||
                norm(sub(points[0],points[1]))<=100.*t||
                (norm(sub(points[0],points[1]))-span).abs()>t||
                points.iter().any(|&p|norm(cross(sub(p,line.0),d))>t){return None;}
        }
    }
    Some(es.to_vec())
}
pub fn recess_contacts(b:&BRepTopology,g:&BrepAag,inventory:&Inventory,scale:f64,limit:usize)->Option<Vec<BoreRecessContact>>{
    if g.source()!=DihedralSource::Occt{return Some(Vec::new());}
    if !scale.is_finite()||scale<=0.{return None;}
    let mut planes=BTreeMap::<TopologyId,Vec<(usize,bool)>>::new();
    for (i,v) in inventory.instances.iter().enumerate(){
        if !recess_family(v.key.family)||v.inconsistent_duplicate{continue;}
        for &id in v.key.defining.iter().chain(&v.key.constituent){
            if g.nodes().get(&id).is_some_and(|n|matches!(n.analytic,Some(AnalyticSurface::Plane{..}))){
                planes.entry(id).or_default().push((i,v.key.bottom.contains(&id)));
            }
        }
    }
    let mut out=Vec::new();let mut work=0usize;
    for (i,v) in inventory.instances.iter().enumerate(){
        let Some(w)=wall(g,v,scale)else{continue;};
        for &face in g.neighbours().get(&w.id).into_iter().flat_map(|n|n.keys()){
            let Some(rows)=planes.get(&face)else{continue;};
            for &(j,floor) in rows{
                if work>=limit{return None;}work+=1;
                let recess=&inventory.instances[j];
                if recess.key.solid!=w.solid||recess.key.defining.contains(&w.id)||recess.key.constituent.contains(&w.id){continue;}
                if let Some(edges)=plane_contact(b,g,w,face,floor){
                    out.push(BoreRecessContact{bore:i,recess:j,face,kind:if floor{BoreRecessKind::FloorMouth}else{BoreRecessKind::SideOpening},edges});
                }
            }
        }
    }
    out.sort_by_key(|r|(r.bore,r.recess,r.face,r.kind));
    Some(out)
}

#[cfg(test)]
mod tests{
    use super::*;
    fn w(id:u64,origin:[f64;3],axis:[f64;3],radius:f64,center:[f64;3],span:f64)->Wall{
        Wall{id:TopologyId(id),solid:TopologyId(91),origin,axis,radius,center,span,tol:1e-7,partial:true}
    }
    #[test]
    fn smooth_continuation_requires_native_generator_and_valid_wall_records(){
        use crate::machining::{test_support::Builder,feature_instances::{InstanceKey,Instance}};
        use cad_ir::topology::{SurfaceGeometry,Point3,Direction3};
        use EdgeAdjacencyKind::{Smooth,Convex};
        let mut b=Builder::new();
        let (o,a,c,d)=([0,0,0],[4,0,0],[0,4,0],[-4,0,0]);
        let (p,q,r,u)=([0,0,6],[4,0,6],[0,4,6],[-4,0,6]);
        b.face(1,[0.,0.,1.],&[vec![o,a,c,d]]);
        b.face(2,[0.,0.,1.],&[vec![p,q,r,u]]);
        b.face(3,[0.,1.,0.],&[vec![o,p,q,a]]);
        b.face(4,[0.,1.,0.],&[vec![d,u,p,o]]);
        b.face(5,[1.,1.,0.],&[vec![a,q,r,c]]);
        b.face(6,[-1.,1.,0.],&[vec![c,r,u,d]]);
        let mut b=b.finish();
        for id in [5,6]{
            b.faces.iter_mut().find(|f|f.id==TopologyId(id)).unwrap().surface=
                SurfaceGeometry::Cylinder{origin:Point3([0.;3]),axis:Direction3([0.,0.,1.]),radius:4.};
        }
        let mut g=BrepAag::index(&b).unwrap();
        let edge=g.shared_edges(TopologyId(5),TopologyId(6))[0];
        let labels=BTreeMap::from([(edge,Smooth)]);
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let instances=[5,6].into_iter().map(|id|Instance{
            key:InstanceKey{family:Family::PartialBoreWallCandidate,solid:TopologyId(91),defining:vec![TopologyId(id)],
                constituent:Vec::new(),hosts:Vec::new(),bottom:Vec::new()},
            parameters:serde_json::json!({"carrier_diameter_mm":8.,"axial_bounds_span_mm":6.,
                "axis":[0.,0.,1.],"center_mm":[0.,0.,3.],"tolerance_mm":1e-7}),
            evidence:vec![id as usize],inconsistent_duplicate:false
        }).collect();
        let inv=Inventory{instances,..Inventory::default()};
        let links=recognize(&b,&g,&inv,1.,100).unwrap();
        assert_eq!(links,vec![BoreLink{a:0,b:1,kind:BoreLinkKind::SmoothContinuation,through:None,edges:vec![edge]}]);
        assert!(recognize(&b,&g,&inv,1.,0).is_none());
        let mut grouped=inv.clone();grouped.bore_links=links.clone();grouped.bore_links_complete=true;
        let result=groups(&g,&grouped,1.,100).unwrap();
        assert_eq!(result.len(),1);assert_eq!(result[0].members,vec![0,1]);
        assert_eq!(result[0].source_edges,vec![edge]);
        assert_eq!(result[0].bounds_mm,vec![[0.,6.]]);
        assert_eq!(result[0].diameter_mm,8.);
        assert!(result[0].gaps_mm.is_empty()&&result[0].witnesses.is_empty());
        assert!(groups(&g,&grouped,1.,0).is_none());
        let mut ambiguous=grouped.clone();ambiguous.bore_links.push(links[0].clone());
        assert!(groups(&g,&ambiguous,1.,100).unwrap().is_empty());
        let mut forged=grouped.clone();forged.bore_links[0].edges=vec![TopologyId(u64::MAX)];
        assert!(groups(&g,&forged,1.,100).unwrap().is_empty());
        let mut repeated=grouped.clone();repeated.bore_links[0].edges.push(edge);
        assert!(groups(&g,&repeated,1.,100).unwrap().is_empty());
        grouped.bore_links_complete=false;assert!(groups(&g,&grouped,1.,100).is_none());
        let mut bad=inv.clone();bad.instances[1].parameters["carrier_diameter_mm"]=serde_json::json!(10.);
        assert!(recognize(&b,&g,&bad,1.,100).unwrap().is_empty());
        let mut bad=inv.clone();bad.instances[1].inconsistent_duplicate=true;
        assert!(recognize(&b,&g,&bad,1.,100).unwrap().is_empty());
        g.set_dihedrals(&BTreeMap::from([(edge,Convex)]),DihedralSource::Occt);
        assert!(recognize(&b,&g,&inv,1.,100).unwrap().is_empty());
        g.set_dihedrals(&labels,DihedralSource::Legacy);
        assert!(recognize(&b,&g,&inv,1.,100).unwrap().is_empty());
        // A false line with the right source vertex IDs is not a valid
        // generator; the curve carrier and range must agree too.
        let e=b.edges.iter_mut().find(|e|e.id==edge).unwrap();
        e.curve=CurveGeometry::Line{origin:Point3([0.,4.,0.]),direction:Direction3([1.,0.,0.])};
        let mut bad_g=BrepAag::index(&b).unwrap();
        bad_g.set_dihedrals(&labels,DihedralSource::Occt);
        assert!(recognize(&b,&bad_g,&inv,1.,100).unwrap().is_empty());
    }

    #[test]
    fn recess_openings_require_actual_circle_or_generator_and_convex_contact(){
        use crate::machining::{test_support::Builder,feature_instances::InstanceKey};
        use cad_ir::topology::{SurfaceGeometry,Point3,Direction3,ParameterRange};
        use EdgeAdjacencyKind::{Convex,Concave};
        let mut builder=Builder::new();
        let (o,a,c)=([0,0,0],[4,0,0],[0,4,0]);
        let (p,q,r)=([0,0,6],[4,0,6],[0,4,6]);
        builder.face(1,[0.,0.,1.],&[vec![o,a,c]]);
        builder.face(2,[0.,0.,1.],&[vec![p,q,r]]);
        builder.face(3,[0.,1.,0.],&[vec![o,p,q,a]]);
        builder.face(4,[1.,0.,0.],&[vec![o,c,r,p]]);
        builder.face(5,[1.,1.,0.],&[vec![a,q,r,c]]);
        let mut b=builder.finish();
        b.faces.iter_mut().find(|f|f.id==TopologyId(5)).unwrap().surface=
            SurfaceGeometry::Cylinder{origin:Point3([0.;3]),axis:Direction3([0.,0.,1.]),radius:4.};
        let initial=BrepAag::index(&b).unwrap();
        let arc=initial.shared_edges(TopologyId(1),TopologyId(5))[0];
        let line=initial.shared_edges(TopologyId(3),TopologyId(5))[0];
        let e=b.edges.iter_mut().find(|e|e.id==arc).unwrap();
        e.curve=CurveGeometry::Circle{center:Point3([0.;3]),axis:Direction3([0.,0.,1.]),radius:4., ref_dir: None};
        e.range=ParameterRange{start:0.,end:std::f64::consts::FRAC_PI_2};
        let mut g=BrepAag::index(&b).unwrap();
        let labels=BTreeMap::from([(arc,Convex),(line,Convex)]);
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let bore=Instance{key:InstanceKey{family:Family::PartialBoreWallCandidate,solid:TopologyId(91),
            defining:vec![TopologyId(5)],constituent:Vec::new(),hosts:Vec::new(),bottom:Vec::new()},
            parameters:serde_json::json!({"carrier_diameter_mm":8.,"axial_bounds_span_mm":6.,
                "axis":[0.,0.,1.],"center_mm":[0.,0.,3.],"tolerance_mm":1e-7}),
            evidence:vec![0],inconsistent_duplicate:false};
        let recess=Instance{key:InstanceKey{family:Family::ParallelWallRecess,solid:TopologyId(91),
            defining:vec![TopologyId(1)],constituent:vec![TopologyId(3)],hosts:Vec::new(),bottom:vec![TopologyId(1)]},
            parameters:serde_json::Value::Null,evidence:vec![1],inconsistent_duplicate:false};
        let inv=Inventory{instances:vec![bore,recess],..Inventory::default()};
        let contacts=recess_contacts(&b,&g,&inv,1.,100).unwrap();
        assert_eq!(contacts.len(),2);
        assert_eq!(contacts[0].kind,BoreRecessKind::FloorMouth);assert_eq!(contacts[0].edges,vec![arc]);
        assert_eq!(contacts[1].kind,BoreRecessKind::SideOpening);assert_eq!(contacts[1].edges,vec![line]);
        assert!(recess_contacts(&b,&g,&inv,1.,1).is_none());
        let mut bad=labels.clone();bad.insert(arc,Concave);
        g.set_dihedrals(&bad,DihedralSource::Occt);
        let contacts=recess_contacts(&b,&g,&inv,1.,100).unwrap();
        assert_eq!(contacts.len(),1);assert_eq!(contacts[0].kind,BoreRecessKind::SideOpening);
        let e=b.edges.iter_mut().find(|e|e.id==arc).unwrap();
        e.range.end=std::f64::consts::PI;
        let mut bad_g=BrepAag::index(&b).unwrap();bad_g.set_dihedrals(&labels,DihedralSource::Occt);
        let contacts=recess_contacts(&b,&bad_g,&inv,1.,100).unwrap();
        assert_eq!(contacts.len(),1);assert_eq!(contacts[0].kind,BoreRecessKind::SideOpening);
    }

    #[test]
    fn transverse_requires_finite_wall_reach_and_is_carrier_origin_invariant(){
        let a=w(1,[0.;3],[0.,0.,1.],3.,[0.,0.,0.],10.);
        let b=w(2,[0.;3],[1.,0.,0.],2.,[0.,0.,0.],10.);
        assert!(transverse(a,b));
        let mut shifted=b;shifted.origin[0]=1e6;
        assert!(transverse(a,shifted));
        shifted.center[0]=100.;
        assert!(!transverse(a,shifted),"infinite axes alone cannot establish a contact");
        let mut tangent=b;tangent.center[1]=5.;tangent.origin[1]=5.;
        assert!(!transverse(a,tangent));
        let mut reverse=b;reverse.axis=[-1.,0.,0.];
        assert!(transverse(a,reverse));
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
