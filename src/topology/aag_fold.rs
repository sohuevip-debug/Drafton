//! Non-destructive virtual suppression of native, validated transition faces.
//! Analysis Situs inspired graph view, NOT an OCCT defeaturing operation.
//! Synthetic arcs carry provenance, never a guessed dihedral or source edge ID.
use std::{collections::{BTreeMap,BTreeSet},sync::Arc};
use cad_ir::topology::TopologyId;
use crate::topology::brep_aag::{BrepAag,DihedralSource,EdgeTopology,SurfaceKind};
use crate::topology::EdgeAdjacencyKind;
use crate::topology::topology_features::{TopoGeomFeature,TopoGeomFeatureKind};

#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum TransitionKind{Fillet,Chamfer}
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct Contact{
    pub transition:TopologyId,
    pub neighbor:TopologyId,
    pub edges:Vec<TopologyId>,
}
#[derive(Clone,Debug)]
pub struct VirtualBridge{
    pub kind:TransitionKind,
    pub hosts:[TopologyId;2],
    pub suppressed:Vec<TopologyId>,
    pub host_contacts:Vec<Contact>,
    pub internal_seams:Vec<Contact>,
    /// Retained for later terminal reconstruction, not converted into arcs.
    pub terminal_contacts:Vec<Contact>,
}
#[derive(Clone,Copy,Debug)]
struct Piece{kind:TransitionKind,hosts:[TopologyId;2]}
#[derive(Clone,Debug)]
pub struct FoldedAag{
    base:Arc<BrepAag>,
    hidden:BTreeSet<TopologyId>,
    bridges:BTreeMap<(TopologyId,TopologyId),Vec<VirtualBridge>>,
    virtual_neighbours:BTreeMap<TopologyId,BTreeSet<TopologyId>>,
    rejected:usize,
}
/// Deliberately not interchangeable with an actual topological edge.
#[derive(Debug)]
pub enum Connection<'a>{
    Real(&'a [TopologyId]),
    Inferred(&'a [VirtualBridge]),
}
fn single_kind(kind:TopoGeomFeatureKind)->Option<TransitionKind>{
    match kind{
        TopoGeomFeatureKind::FilletTransitionFace=>Some(TransitionKind::Fillet),
        TopoGeomFeatureKind::ChamferTransitionFace=>Some(TransitionKind::Chamfer),
        _=>None,
    }
}
fn group_kind(kind:TopoGeomFeatureKind)->Option<TransitionKind>{
    match kind{
        TopoGeomFeatureKind::ContinuousFilletGroup=>Some(TransitionKind::Fillet),
        TopoGeomFeatureKind::ContinuousChamferGroup=>Some(TransitionKind::Chamfer),
        _=>None,
    }
}
fn key(a:TopologyId,b:TopologyId)->(TopologyId,TopologyId){(a.min(b),a.max(b))}

impl FoldedAag{
    /// Use only native transition candidates before legacy evidence is appended.
    pub fn from_native_transitions(base:Arc<BrepAag>,features:&[TopoGeomFeature])->Self{
        let mut view=Self{base,hidden:BTreeSet::new(),bridges:BTreeMap::new(),
            virtual_neighbours:BTreeMap::new(),rejected:0};
        if view.base.source()!=DihedralSource::Occt{return view;}
        let mut pieces=BTreeMap::<TopologyId,Piece>::new();
        let mut duplicate=BTreeSet::new();
        let mut all_candidates=BTreeSet::new();
        for f in features{
            let Some(kind)=single_kind(f.kind)else{continue;};
            all_candidates.insert(f.entity_id);
            if f.entity_kind!="Face"||f.related_entity_ids.len()!=2{
                duplicate.insert(f.entity_id);continue;
            }
            let mut hosts=[f.related_entity_ids[0],f.related_entity_ids[1]];hosts.sort_unstable();
            if hosts[0]==hosts[1]||hosts.contains(&f.entity_id){
                duplicate.insert(f.entity_id);continue;
            }
            if pieces.insert(f.entity_id,Piece{kind,hosts}).is_some(){duplicate.insert(f.entity_id);}
        }
        // Group evidence is the existing native constant-section chain verifier,
        // not a connected-component guess. Conflicting groups are not split into
        // individually suppressed faces.
        let mut proposed=Vec::<(TransitionKind,Vec<TopologyId>)>::new();
        let mut membership=BTreeMap::<TopologyId,usize>::new();
        for f in features{
            let Some(kind)=group_kind(f.kind)else{continue;};
            let mut ids=vec![f.entity_id];ids.extend(f.related_entity_ids.iter().copied());
            let count=ids.len();ids.sort_unstable();ids.dedup();
            for &id in &ids{*membership.entry(id).or_default()+=1;all_candidates.insert(id);}
            if f.entity_kind!="Face"||ids.len()!=count||count<2{
                duplicate.extend(ids);view.rejected+=1;continue;
            }
            proposed.push((kind,ids));
        }
        for (&id,piece) in &pieces{
            if !membership.contains_key(&id){proposed.push((piece.kind,vec![id]));}
        }
        for (kind,ids) in proposed{
            if ids.iter().any(|id|duplicate.contains(id)||membership.get(id).copied().unwrap_or(0)>1){
                view.rejected+=1;continue;
            }
            let Some(bridge)=verify_bridge(&view.base,kind,&ids,&pieces,&all_candidates)else{
                view.rejected+=1;continue;
            };
            // The base is immutable. Separate groups may bridge the same
            // host pair, but are preserved as separate evidence records.
            if ids.iter().any(|id|view.hidden.contains(id)){view.rejected+=1;continue;}
            view.hidden.extend(ids);
            let [a,b]=bridge.hosts;
            view.virtual_neighbours.entry(a).or_default().insert(b);
            view.virtual_neighbours.entry(b).or_default().insert(a);
            view.bridges.entry((a,b)).or_default().push(bridge);
        }
        view
    }
    pub fn hidden(&self)->&BTreeSet<TopologyId>{&self.hidden}
    pub fn bridges(&self)->&BTreeMap<(TopologyId,TopologyId),Vec<VirtualBridge>>{&self.bridges}
    pub fn rejected(&self)->usize{self.rejected}
    pub fn visible_count(&self)->usize{self.base.nodes().len()-self.hidden.len()}
    pub fn is_visible(&self,id:TopologyId)->bool{
        self.base.nodes().contains_key(&id)&&!self.hidden.contains(&id)
    }
    pub fn connection(&self,a:TopologyId,b:TopologyId)->Option<Connection<'_>>{
        if a==b||!self.is_visible(a)||!self.is_visible(b){return None;}
        let real=self.base.shared_edges(a,b);
        if !real.is_empty(){return Some(Connection::Real(real));}
        self.bridges.get(&key(a,b)).map(|arcs|Connection::Inferred(arcs.as_slice()))
    }
    /// A caller must explicitly opt into inferred connectivity.
    pub fn neighbours(&self,id:TopologyId,include_inferred:bool)->BTreeSet<TopologyId>{
        if !self.is_visible(id){return BTreeSet::new();}
        let mut result:BTreeSet<_>=self.base.neighbours()[&id].keys().copied()
            .filter(|&other|self.is_visible(other)).collect();
        if include_inferred{
            if let Some(ids)=self.virtual_neighbours.get(&id){result.extend(ids.iter().copied());}
        }
        result
    }
    pub fn components(&self,allowed:&BTreeSet<TopologyId>,include_inferred:bool)->Vec<Vec<TopologyId>>{
        let mut seen=BTreeSet::new();let mut result=Vec::new();
        for &start in allowed{
            if !self.is_visible(start)||seen.contains(&start){continue;}
            let mut stack=vec![start];let mut part=Vec::new();
            while let Some(id)=stack.pop(){
                if !allowed.contains(&id)||!seen.insert(id){continue;}
                part.push(id);stack.extend(self.neighbours(id,include_inferred));
            }
            part.sort_unstable();result.push(part);
        }
        result
    }
}

fn clean_closed_face(g:&BrepAag,id:TopologyId)->bool{
    let Some(node)=g.nodes().get(&id)else{return false;};
    node.closed_solid&&node.solids.len()==1&&node.shells.len()==1&&
        node.tolerance.is_finite()&&node.tolerance>=0.0&&node.analytic.is_some()&&
        !g.face_edges(id).is_empty()&&g.face_edges(id).iter().all(|e|
            matches!(g.edges()[e].topology,EdgeTopology::Manifold|EdgeTopology::Seam))
}
fn same_owner(g:&BrepAag,a:TopologyId,b:TopologyId)->bool{
    let (Some(a),Some(b))=(g.nodes().get(&a),g.nodes().get(&b))else{return false;};
    a.solids.len()==1&&a.shells.len()==1&&a.solids==b.solids&&a.shells==b.shells
}
fn all_native(g:&BrepAag,edges:&[TopologyId],kind:EdgeAdjacencyKind)->bool{
    !edges.is_empty()&&kind!=EdgeAdjacencyKind::Unknown&&edges.iter().all(|e|g.dihedrals().get(e)==Some(&kind))
}
fn verify_bridge(g:&BrepAag,kind:TransitionKind,ids:&[TopologyId],
    pieces:&BTreeMap<TopologyId,Piece>,all_candidates:&BTreeSet<TopologyId>)->Option<VirtualBridge>{
    let first=*ids.first()?;
    let host=pieces.get(&first)?.hosts;
    let [a,b]=host;
    let members:BTreeSet<_>=ids.iter().copied().collect();
    // Never create a virtual parallel arc over an existing physical contact,
    // including ambiguous edges. Never suppress another group's host.
    if members.len()!=ids.len()||all_candidates.contains(&a)||all_candidates.contains(&b)||
        g.touches(a,b)||!clean_closed_face(g,a)||!clean_closed_face(g,b)||!same_owner(g,a,b){return None;}
    let mut host_contacts=Vec::new();let mut internal_seams=Vec::new();let mut terminal_contacts=Vec::new();
    let mut sharp=None;
    let mut internal_degree=BTreeMap::<TopologyId,usize>::new();
    for &id in ids{
        let piece=pieces.get(&id)?;
        if piece.kind!=kind||piece.hosts!=host||!clean_closed_face(g,id)||!same_owner(g,id,a){return None;}
        let surface=g.nodes()[&id].surface;
        let valid_surface=match kind{
            TransitionKind::Fillet=>matches!(surface,SurfaceKind::Cylinder|SurfaceKind::Torus),
            TransitionKind::Chamfer=>surface==SurfaceKind::Plane,
        };
        if !valid_surface{return None;}
        for neighbor in host{
            let edges=g.shared_edges(id,neighbor);
            match kind{
                TransitionKind::Fillet=>if !all_native(g,edges,EdgeAdjacencyKind::Smooth){return None;},
                TransitionKind::Chamfer=>{
                    let k=g.pair_kind(id,neighbor);
                    if !matches!(k,EdgeAdjacencyKind::Convex|EdgeAdjacencyKind::Concave)||
                        !all_native(g,edges,k)||sharp.is_some_and(|old|old!=k){return None;}
                    sharp=Some(k);
                }
            }
            host_contacts.push(Contact{transition:id,neighbor,edges:edges.to_vec()});
        }
        let mut degree=0;
        for (&neighbor,edges) in &g.neighbours()[&id]{
            if host.contains(&neighbor){continue;}
            if !same_owner(g,id,neighbor){return None;}
            let contact=Contact{transition:id,neighbor,edges:edges.clone()};
            if members.contains(&neighbor){
                if !all_native(g,edges,EdgeAdjacencyKind::Smooth){return None;}
                degree+=1;
                if id<neighbor{internal_seams.push(contact);}
            }else{
                // Adjacent candidate outside this certified chain: don't
                // assume it is an end cap or invent a longer virtual feature.
                if all_candidates.contains(&neighbor){return None;}
                terminal_contacts.push(contact);
            }
        }
        if degree>2{return None;}
        internal_degree.insert(id,degree);
    }
    if ids.len()>1{
        if internal_seams.len()+1!=ids.len()||
            internal_degree.values().filter(|&&d|d==1).count()!=2||
            internal_degree.values().any(|&d|d==0)||
            g.subgraph_components(&members).len()!=1{return None;}
    }
    Some(VirtualBridge{kind,hosts:host,suppressed:ids.to_vec(),host_contacts,internal_seams,terminal_contacts})
}

#[cfg(test)]
mod tests{
    use super::*;
    use cad_ir::topology::{BRepTopology,BRepFace,BRepEdge,BRepWire,BRepShell,BRepSolid,
        CurveGeometry,SurfaceGeometry,Direction3,Point3,Orientation,ParameterRange,WireRole};
    use EdgeAdjacencyKind::{Smooth,Convex,Concave};
    fn fixture(split:bool,direct:bool)->Arc<BrepAag>{fixture_with_kind(split,direct,TransitionKind::Fillet)}
    fn fixture_with_kind(split:bool,direct:bool,kind:TransitionKind)->Arc<BrepAag>{
        // Pure graph fixture: geometry candidates below stand for the output
        // of the independent analytic transition verifier.
        let mut pairs=vec![(10,1,3),(11,2,3),(12,3,5),(13,1,5),(14,2,5)];
        if split{pairs.extend([(15,3,4),(16,1,4),(17,2,4),(18,4,5)]);}
        if direct{pairs.push((19,1,2));}
        let faces:Vec<u64>=if split{vec![1,2,3,4,5]}else{vec![1,2,3,5]};
        let mut fs=Vec::new();let mut wires=Vec::new();
        for &id in &faces{
            let ids=pairs.iter().filter(|&&(_,a,b)|a==id||b==id).map(|&(e,_,_)|TopologyId(e)).collect();
            wires.push(BRepWire{id:TopologyId(id+30),edges:ids,edge_uses:Vec::new(),is_closed:true});
            fs.push(BRepFace{id:TopologyId(id),wires:vec![TopologyId(id+30)],wire_roles:vec![WireRole::Outer],
                edge_curves:Vec::new(),uv_bounds:None,u_periodic:false,v_periodic:false,
                surface:if (id==3||id==4)&&kind==TransitionKind::Fillet{SurfaceGeometry::Cylinder{origin:Point3([0.0;3]),axis:Direction3([0.0,0.0,1.0]),radius:2.0}}
                else{SurfaceGeometry::Plane{origin:Point3([0.0;3]),normal:Direction3([0.0,0.0,1.0])}},
                orientation:Orientation::Forward,tolerance:1.0e-7,material_index:None});
        }
        let edges=pairs.iter().map(|&(id,_,_)|BRepEdge{id:TopologyId(id),vertices:Vec::new(),
            curve:CurveGeometry::Line{origin:Point3([0.0;3]),direction:Direction3([1.0,0.0,0.0])},
            range:ParameterRange{start:0.0,end:1.0},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:false}).collect();
        let brep=BRepTopology{vertices:Vec::new(),edges,wires,faces:fs,loops:Vec::new(),coedges:Vec::new(),
            shells:vec![BRepShell{id:TopologyId(70),faces:faces.into_iter().map(TopologyId).collect(),is_closed:true}],
            solids:vec![BRepSolid{id:TopologyId(71),shells:vec![TopologyId(70)]}],regions:Vec::new(),bodies:Vec::new(),compounds:Vec::new()};
        let mut g=BrepAag::index(&brep).unwrap();
        g.set_dihedrals(&pairs.iter().map(|&(id,_,_)|(TopologyId(id),if id==15||kind==TransitionKind::Fillet&&[10,11,16,17].contains(&id){Smooth}else{Convex})).collect(),DihedralSource::Occt);
        Arc::new(g)
    }
    fn piece(id:u64)->TopoGeomFeature{
        TopoGeomFeature{kind:TopoGeomFeatureKind::FilletTransitionFace,entity_id:TopologyId(id),entity_kind:"Face",
            related_entity_ids:vec![TopologyId(1),TopologyId(2)],detail:String::new()}
    }
    fn group()->TopoGeomFeature{
        TopoGeomFeature{kind:TopoGeomFeatureKind::ContinuousFilletGroup,entity_id:TopologyId(3),entity_kind:"Face",
            related_entity_ids:vec![TopologyId(4)],detail:String::new()}
    }
    #[test]
    fn single_suppression_is_reversible_and_keeps_real_and_inferred_distinct(){
        let base=fixture(false,false);
        let v=FoldedAag::from_native_transitions(base.clone(),&[piece(3)]);
        assert_eq!(v.hidden(),&BTreeSet::from([TopologyId(3)]));
        assert_eq!(v.visible_count(),3);
        let Some(Connection::Inferred(bridges))=v.connection(TopologyId(1),TopologyId(2))else{panic!("missing bridge");};
        assert_eq!(bridges.len(),1);assert_eq!(bridges[0].host_contacts.len(),2);
        assert_eq!(bridges[0].terminal_contacts.len(),1);
        assert!(matches!(v.connection(TopologyId(1),TopologyId(5)),Some(Connection::Real(_))));
        assert!(v.connection(TopologyId(3),TopologyId(5)).is_none());
        assert!(base.shared_edges(TopologyId(1),TopologyId(2)).is_empty());
        assert_eq!(base.shared_edges(TopologyId(1),TopologyId(3)),&[TopologyId(10)]);
        let allowed=BTreeSet::from([TopologyId(1),TopologyId(2)]);
        assert_eq!(v.components(&allowed,false).len(),2);
        assert_eq!(v.components(&allowed,true).len(),1);
    }
    #[test]
    fn split_requires_verified_group_and_smooth_internal_seam(){
        let base=fixture(true,false);
        assert!(FoldedAag::from_native_transitions(base.clone(),&[piece(3),piece(4)]).hidden().is_empty());
        let records=[piece(3),piece(4),group()];
        let v=FoldedAag::from_native_transitions(base.clone(),&records);
        assert_eq!(v.hidden().len(),2);
        let b=&v.bridges()[&(TopologyId(1),TopologyId(2))][0];
        assert_eq!(b.internal_seams.len(),1);assert_eq!(b.host_contacts.len(),4);
        let mut g=(*base).clone();let mut values=g.dihedrals().clone();values.insert(TopologyId(15),Concave);
        g.set_dihedrals(&values,DihedralSource::Occt);
        assert!(FoldedAag::from_native_transitions(Arc::new(g),&records).hidden().is_empty());
        assert!(FoldedAag::from_native_transitions(base,&[piece(3),piece(4),group(),group()]).hidden().is_empty());
    }
    #[test]
    fn chamfer_requires_consistent_sharp_host_edges(){
        let base=fixture_with_kind(false,false,TransitionKind::Chamfer);
        let mut candidate=piece(3);candidate.kind=TopoGeomFeatureKind::ChamferTransitionFace;
        let v=FoldedAag::from_native_transitions(base.clone(),&[candidate.clone()]);
        assert_eq!(v.hidden().len(),1);
        assert_eq!(v.bridges()[&(TopologyId(1),TopologyId(2))][0].kind,TransitionKind::Chamfer);
        let mut g=(*base).clone();let mut values=g.dihedrals().clone();values.insert(TopologyId(11),Concave);
        g.set_dihedrals(&values,DihedralSource::Occt);
        assert!(FoldedAag::from_native_transitions(Arc::new(g),&[candidate]).hidden().is_empty());
    }
    #[test]
    fn no_virtual_arc_over_real_contact_or_legacy_classification(){
        let base=fixture(false,true);
        assert!(FoldedAag::from_native_transitions(base,&[piece(3)]).hidden().is_empty());
        let mut g=(*fixture(false,false)).clone();
        let values=g.dihedrals().clone();g.set_dihedrals(&values,DihedralSource::Legacy);
        assert!(FoldedAag::from_native_transitions(Arc::new(g),&[piece(3)]).hidden().is_empty());
    }
}
