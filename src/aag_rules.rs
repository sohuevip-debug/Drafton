//! Native AAG rule engine. Matches are hypotheses, never machining facts.
//! Connected, injective, labelled subgraph search with explicit budgets.
//! No dependency on Quiddity geometry or recognition.
use std::collections::{BTreeMap,BTreeSet};
use cad_ir::topology::{TopologyId,BRepTopology,CurveGeometry};
use crate::brep_aag::{BrepAag,SurfaceKind,CurveKind,EdgeTopology,DihedralSource,AnalyticSurface};
use crate::feature_recognition::EdgeAdjacencyKind;

#[derive(Clone,Copy,Debug,Default)]
pub struct NodeRule{
    pub surface:Option<SurfaceKind>,
    pub analytic:bool,
    pub closed_solid:bool,
    pub clean_boundary:bool,
    pub simple_trim:bool,
    pub min_degree:usize,
}
impl NodeRule{
    fn accepts(self,g:&BrepAag,id:TopologyId)->bool{
        let Some(node)=g.nodes().get(&id)else{return false;};
        if !node.tolerance.is_finite()||node.tolerance<0.0||
            self.surface.is_some_and(|s|node.surface!=s)||
            (self.analytic&&node.analytic.is_none())||
            (self.simple_trim&&(!node.trim.has_one_closed_outer()||node.trim.inner!=0))||
            (self.clean_boundary&&g.has_ambiguous_boundary(id))||
            g.neighbours()[&id].len()<self.min_degree{return false;}
        if self.closed_solid&&(!node.closed_solid||g.face_edges(id).is_empty()||
            g.face_edges(id).iter().any(|e|!matches!(g.edges()[e].topology,EdgeTopology::Manifold|EdgeTopology::Seam))){
            return false;
        }
        true
    }
}

#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum LinkRule{
    Adjacent,
    /// Every shared edge must carry this native OCCT classification.
    AllDihedral(EdgeAdjacencyKind),
    /// No common source edge, even one excluded as ambiguous/nonmanifold.
    NoContact,
}
#[derive(Clone,Copy,Debug)]
pub struct PairRule{
    pub roles:[usize;2],
    pub link:LinkRule,
    pub curve:Option<CurveKind>,
    pub shared_min:usize,
    pub shared_max:usize,
}
impl PairRule{
    fn positive(self)->bool{self.link!=LinkRule::NoContact}
    fn accepts(self,g:&BrepAag,a:TopologyId,b:TopologyId)->bool{
        if self.link==LinkRule::NoContact{return !g.touches(a,b);}
        let shared=g.shared_edges(a,b);
        if shared.is_empty()||shared.len()<self.shared_min||shared.len()>self.shared_max{return false;}
        // Do not silently ignore a second ambiguous edge between the pair.
        if g.face_edges(a).iter().any(|e|g.edge_faces(*e).contains(&b)&&!shared.contains(e)){return false;}
        if let Some(kind)=self.curve{
            if shared.iter().any(|e|{let attr=&g.edges()[e];attr.curve!=kind||!attr.analytic_valid}){return false;}
        }
        match self.link{
            LinkRule::Adjacent=>true,
            LinkRule::AllDihedral(kind)=>g.source()==DihedralSource::Occt&&kind!=EdgeAdjacencyKind::Unknown&&
                shared.iter().all(|id|g.dihedrals().get(id)==Some(&kind)),
            LinkRule::NoContact=>false,
        }
    }
}

#[derive(Clone,Debug)]
pub struct Pattern{
    pub nodes:Vec<NodeRule>,
    pub pairs:Vec<PairRule>,
    pub same_solid:bool,
    /// If true, any unlisted role pair must have no raw edge contact.
    pub induced:bool,
}
impl Pattern{
    fn validate(&self)->Result<(),SearchError>{
        let n=self.nodes.len();
        if n==0||n>8{return Err(SearchError::InvalidPattern);}
        let mut seen=BTreeSet::new();
        let mut graph=vec![Vec::new();n];
        for rule in &self.pairs{
            let [a,b]=rule.roles;
            if a>=n||b>=n||a==b||!seen.insert((a.min(b),a.max(b))){return Err(SearchError::InvalidPattern);}
            if rule.positive(){
                if rule.shared_min==0||rule.shared_min>rule.shared_max||
                    rule.link==LinkRule::AllDihedral(EdgeAdjacencyKind::Unknown){return Err(SearchError::InvalidPattern);}
                graph[a].push(b);graph[b].push(a);
            }else if rule.curve.is_some()||rule.shared_min!=0||rule.shared_max!=0{return Err(SearchError::InvalidPattern);}
        }
        let mut pending=vec![0];let mut reached=BTreeSet::new();
        while let Some(i)=pending.pop(){
            if reached.insert(i){pending.extend(graph[i].iter().copied());}
        }
        if reached.len()!=n{return Err(SearchError::InvalidPattern);}
        Ok(())
    }
}
#[derive(Clone,Copy,Debug)]
pub struct SearchLimits{
    /// Counts initial role-domain tests, candidate assignments and pair checks.
    pub work:usize,
    pub matches:usize,
}
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum SearchError{InvalidPattern,WorkLimit,MatchLimit}
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct Match{
    /// Ordered by rule role, not by traversal order. Distinct roles cannot
    /// map to the same face. Symmetric roles remain distinct assignments.
    pub faces:Vec<TopologyId>,
}
struct Budget{remaining:usize,limit:usize}
impl Budget{
    fn tick(&mut self)->Result<(),SearchError>{
        self.remaining=self.remaining.checked_sub(1).ok_or(SearchError::WorkLimit)?;
        Ok(())
    }
}

pub fn find_matches(g:&BrepAag,p:&Pattern,allowed:Option<&BTreeSet<TopologyId>>,limits:SearchLimits)
    ->Result<Vec<Match>,SearchError>{
    p.validate()?;
    if limits.work==0{return Err(SearchError::WorkLimit);}
    if limits.matches==0{return Err(SearchError::MatchLimit);}
    let mut budget=Budget{remaining:limits.work,limit:limits.matches};
    let mut domains=vec![BTreeSet::new();p.nodes.len()];
    for (role,rule) in p.nodes.iter().enumerate(){
        for &id in g.nodes().keys(){
            budget.tick()?;
            if allowed.is_some_and(|a|!a.contains(&id))||!rule.accepts(g,id){continue;}
            if p.same_solid&&g.nodes()[&id].solids.len()!=1{continue;}
            domains[role].insert(id);
        }
        if domains[role].is_empty(){return Ok(Vec::new());}
    }
    let mut pair_rules=BTreeMap::new();
    for rule in &p.pairs{
        let [a,b]=rule.roles;pair_rules.insert((a.min(b),a.max(b)),*rule);
    }
    let mut out=Vec::new();
    let mut assignment=vec![None;p.nodes.len()];
    search(g,p,&domains,&pair_rules,&mut assignment,&mut budget,&mut out)?;
    // On any exhausted budget the entire search returns Err, never a partial
    // inventory masquerading as an exhaustive result.
    Ok(out)
}
fn search(g:&BrepAag,p:&Pattern,domains:&[BTreeSet<TopologyId>],
    pairs:&BTreeMap<(usize,usize),PairRule>,assigned:&mut[Option<TopologyId>],
    budget:&mut Budget,out:&mut Vec<Match>)->Result<(),SearchError>{
    if assigned.iter().all(Option::is_some){
        if out.len()==budget.limit{return Err(SearchError::MatchLimit);}
        out.push(Match{faces:assigned.iter().map(|x|x.unwrap()).collect()});
        return Ok(());
    }
    let root=assigned.iter().all(Option::is_none);
    // Select a frontier role and its smallest already-mapped neighbour set.
    // A connected rule never falls back to a Cartesian scan at later depths.
    let mut best=None;
    for i in 0..assigned.len(){
        if assigned[i].is_some(){continue;}
        let anchor=assigned.iter().enumerate().filter_map(|(j,v)|{
            let id=(*v)?;
            pairs.get(&(i.min(j),i.max(j))).filter(|r|r.positive())?;
            Some(id)
        }).min_by_key(|id|g.neighbours()[id].len());
        if !root&&anchor.is_none(){continue;}
        let size=anchor.map_or(domains[i].len(),|id|g.neighbours()[&id].len().min(domains[i].len()));
        if best.as_ref().map_or(true,|(n,_,_)|size<*n){best=Some((size,i,anchor));}
    }
    let Some((_,role,anchor))=best else{return Err(SearchError::InvalidPattern);};
    let candidates:Box<dyn Iterator<Item=TopologyId>+'_>=match anchor{
        Some(id) if g.neighbours()[&id].len()<domains[role].len()=>Box::new(g.neighbours()[&id].keys().copied()),
        _=>Box::new(domains[role].iter().copied()),
    };
    for id in candidates{
        budget.tick()?;
        if !domains[role].contains(&id)||assigned.contains(&Some(id)){continue;}
        let mut valid=true;
        for (j,other) in assigned.iter().enumerate(){
            let Some(other)=*other else{continue;};
            budget.tick()?;
            if p.same_solid&&g.nodes()[&id].solids!=g.nodes()[&other].solids{valid=false;break;}
            let key=(role.min(j),role.max(j));
            if let Some(rule)=pairs.get(&key){
                if !rule.accepts(g,id,other){valid=false;break;}
            }else if p.induced&&g.touches(id,other){valid=false;break;}
        }
        if !valid{continue;}
        assigned[role]=Some(id);
        let result=search(g,p,domains,pairs,assigned,budget,out);
        assigned[role]=None;
        result?;
    }
    Ok(())
}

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
        !edge.tolerance.is_finite()||edge.tolerance<0.0||edge.tolerance>tol{return None;}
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
    if norm(cross(sub(q,p),direction))>tol||norm(sub(p,q))<=tol*100.0{return None;}
    // Work relative to the floor's origin, avoiding absolute world projections.
    let a=dot(sub(p,floor.origin),direction);let b=dot(sub(q,floor.origin),direction);
    if !a.is_finite()||!b.is_finite(){return None;}
    Some([a.min(b),a.max(b)])
}
fn matching_span(a:[f64;2],b:[f64;2],tol:f64)->Option<f64>{
    if (a[0]-b[0]).abs()>tol||(a[1]-b[1]).abs()>tol{return None;}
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
    Some(RecessFloorCandidate{floor:id,walls,rims,width,common_length})
}

#[cfg(test)]
mod tests{
    use super::*;
    use cad_ir::topology::{BRepTopology,BRepFace,BRepEdge,BRepWire,CurveGeometry,SurfaceGeometry,Point3,Direction3,Orientation,ParameterRange,WireRole};
    fn fixture(extra:bool)->BrepAag{
        let face=|id:u64,edges:Vec<u64>|(BRepFace{id:TopologyId(id),wires:vec![TopologyId(id+20)],
            wire_roles:vec![WireRole::Outer],edge_curves:Vec::new(),uv_bounds:None,u_periodic:false,v_periodic:false,
            surface:SurfaceGeometry::Plane{origin:Point3([0.0;3]),normal:Direction3([0.0,0.0,1.0])},
            orientation:Orientation::Forward,tolerance:1.0e-7,material_index:None},
            BRepWire{id:TopologyId(id+20),edges:edges.into_iter().map(TopologyId).collect(),edge_uses:Vec::new(),is_closed:true});
        let edge=|id:u64|BRepEdge{id:TopologyId(id),vertices:Vec::new(),
            curve:CurveGeometry::Line{origin:Point3([0.0;3]),direction:Direction3([1.0,0.0,0.0])},
            range:ParameterRange{start:0.0,end:1.0},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:false};
        let mut a=vec![10,11];let mut b=vec![12];
        if extra{a.push(13);b.push(13);}
        let (f1,w1)=face(1,vec![10,11,12]);let (f2,w2)=face(2,a);let (f3,w3)=face(3,b);
        let (f4,w4)=face(4,Vec::new());
        let mut edges=vec![edge(10),edge(11),edge(12)];if extra{edges.push(edge(13));}
        let brep=BRepTopology{vertices:Vec::new(),edges,wires:vec![w1,w2,w3,w4],faces:vec![f1,f2,f3,f4],
            loops:Vec::new(),coedges:Vec::new(),shells:Vec::new(),solids:Vec::new(),regions:Vec::new(),bodies:Vec::new(),compounds:Vec::new()};
        let mut graph=BrepAag::index(&brep).unwrap();
        graph.set_dihedrals(&BTreeMap::from([(TopologyId(10),EdgeAdjacencyKind::Concave),
            (TopologyId(11),EdgeAdjacencyKind::Concave),(TopologyId(12),EdgeAdjacencyKind::Concave),
            (TopologyId(13),EdgeAdjacencyKind::Convex)]),DihedralSource::Occt);
        graph
    }
    fn pattern()->Pattern{
        let node=NodeRule{surface:Some(SurfaceKind::Plane),analytic:true,clean_boundary:true,..NodeRule::default()};
        Pattern{nodes:vec![NodeRule{min_degree:2,..node},node,node],
            pairs:vec![
                PairRule{roles:[0,1],link:LinkRule::AllDihedral(EdgeAdjacencyKind::Concave),curve:Some(CurveKind::Line),shared_min:2,shared_max:2},
                PairRule{roles:[0,2],link:LinkRule::AllDihedral(EdgeAdjacencyKind::Concave),curve:Some(CurveKind::Line),shared_min:1,shared_max:1},
                PairRule{roles:[1,2],link:LinkRule::NoContact,curve:None,shared_min:0,shared_max:0}],
            same_solid:false,induced:true}
    }
    fn limits()->SearchLimits{SearchLimits{work:1000,matches:10}}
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
    #[test]
    fn labelled_subgraph_preserves_roles_and_all_shared_edges(){
        let graph=fixture(false);
        let p=pattern();
        assert_eq!(find_matches(&graph,&p,None,limits()).unwrap(),
            vec![Match{faces:vec![TopologyId(1),TopologyId(2),TopologyId(3)]}]);
        assert!(find_matches(&graph,&p,Some(&BTreeSet::from([TopologyId(1),TopologyId(2)])),limits()).unwrap().is_empty());
        let mut graph=graph;
        let mut values=graph.dihedrals().clone();values.insert(TopologyId(11),EdgeAdjacencyKind::Convex);
        graph.set_dihedrals(&values,DihedralSource::Occt);
        assert!(find_matches(&graph,&p,None,limits()).unwrap().is_empty());
        values.insert(TopologyId(11),EdgeAdjacencyKind::Concave);
        graph.set_dihedrals(&values,DihedralSource::Legacy);
        assert!(find_matches(&graph,&p,None,limits()).unwrap().is_empty());
    }
    #[test]
    fn induced_and_negative_contact_constraints_reject_extra_connection(){
        let graph=fixture(true);
        let mut p=pattern();
        assert!(find_matches(&graph,&p,None,limits()).unwrap().is_empty());
        p.pairs.pop();
        assert!(find_matches(&graph,&p,None,limits()).unwrap().is_empty());
        p.induced=false;
        assert_eq!(find_matches(&graph,&p,None,limits()).unwrap().len(),1);
    }
    #[test]
    fn search_limits_and_invalid_pattern_fail_closed(){
        let graph=fixture(false);
        let mut p=pattern();
        assert_eq!(find_matches(&graph,&p,None,SearchLimits{work:1,matches:10}),Err(SearchError::WorkLimit));
        p.pairs[0].shared_min=1;p.pairs[0].shared_max=2;
        p.pairs[1].shared_max=2;
        assert_eq!(find_matches(&graph,&p,None,SearchLimits{work:1000,matches:1}),Err(SearchError::MatchLimit));
        p.pairs.truncate(1);
        assert_eq!(find_matches(&graph,&p,None,limits()),Err(SearchError::InvalidPattern));
    }
}
