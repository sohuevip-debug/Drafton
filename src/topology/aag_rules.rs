//! Native AAG rule engine. Matches are hypotheses, never machining facts.
//! Connected, injective, labelled subgraph search with explicit budgets.
//! No dependency on Quiddity geometry or recognition.
use std::collections::{BTreeMap,BTreeSet};
use cad_ir::topology::TopologyId;
use crate::topology::brep_aag::{BrepAag,SurfaceKind,CurveKind,EdgeTopology,DihedralSource};
use crate::topology::EdgeAdjacencyKind;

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
    #[allow(dead_code)] // Retained compatibility or diagnostic interface.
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
