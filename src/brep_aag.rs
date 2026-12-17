//! Geometry-definition-local attributed adjacency graph.
//! Architecture reference: https://analysissitus.org/features/features_aag.html
//! One undirected arc per distinct face pair; all source edges retain identity.
//! No tessellation, world-coordinate copies, or external graph dependencies.
use std::collections::{BTreeMap,BTreeSet,HashMap};
use cad_ir::topology::{BRepTopology,BRepFace,BRepEdge,BRepVertex,BRepWire,TopologyId};
use crate::feature_recognition::EdgeAdjacencyKind;

#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum DihedralSource { Unclassified, Occt, Legacy }
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum EdgeTopology { Unreferenced, Boundary, Seam, Manifold, NonManifold }
#[derive(Clone,Debug)]
pub struct EdgeAttribute {
    pub faces:Vec<TopologyId>,
    pub topology:EdgeTopology,
    pub uses:BTreeMap<TopologyId,usize>,
}
#[derive(Clone,Debug)]
pub struct BrepAag {
    face_indices:HashMap<TopologyId,usize>,
    edge_indices:HashMap<TopologyId,usize>,
    vertex_indices:HashMap<TopologyId,usize>,
    wire_indices:HashMap<TopologyId,usize>,
    edges:BTreeMap<TopologyId,EdgeAttribute>,
    face_edges:BTreeMap<TopologyId,Vec<TopologyId>>,
    neighbours:BTreeMap<TopologyId,BTreeMap<TopologyId,Vec<TopologyId>>>,
    pairs:BTreeMap<(TopologyId,TopologyId),Vec<TopologyId>>,
    components:BTreeMap<TopologyId,usize>,
    dihedrals:BTreeMap<TopologyId,EdgeAdjacencyKind>,
    source:DihedralSource,
}
impl BrepAag {
    pub fn build(brep:&BRepTopology)->Result<Self,String>{
        if let Err(errors)=brep.validate(){
            return Err(format!("CAD-IR B-Rep 拓扑校验失败：{} 项；{}",errors.len(),
                errors.iter().take(8).map(|e|format!("{e:?}")).collect::<Vec<_>>().join("；")));
        }
        Self::index(brep)
    }
    // Kept separate for legacy unit fixtures and callers that already validated.
    pub(crate) fn index(brep:&BRepTopology)->Result<Self,String>{
        let face_indices:HashMap<_,_>=brep.faces.iter().enumerate().map(|(i,f)|(f.id,i)).collect();
        let edge_indices:HashMap<_,_>=brep.edges.iter().enumerate().map(|(i,e)|(e.id,i)).collect();
        let vertex_indices:HashMap<_,_>=brep.vertices.iter().enumerate().map(|(i,v)|(v.id,i)).collect();
        let wire_indices:HashMap<_,_>=brep.wires.iter().enumerate().map(|(i,w)|(w.id,i)).collect();
        if face_indices.len()!=brep.faces.len()||edge_indices.len()!=brep.edges.len()||
            vertex_indices.len()!=brep.vertices.len()||wire_indices.len()!=brep.wires.len(){
            return Err("Duplicate source topology ID".into());
        }
        let mut uses=BTreeMap::<TopologyId,BTreeMap<TopologyId,usize>>::new();
        for face in &brep.faces{
            for wire_id in &face.wires{
                let wire=brep.wires.get(*wire_indices.get(wire_id).ok_or("Missing face wire")?)
                    .ok_or("Wire index invalid")?;
                if wire.edge_uses.is_empty(){
                    for &edge in &wire.edges{*uses.entry(edge).or_default().entry(face.id).or_default()+=1;}
                }else{
                    for edge_use in &wire.edge_uses{*uses.entry(edge_use.edge).or_default().entry(face.id).or_default()+=1;}
                }
            }
            if face.wires.is_empty(){
                for ec in &face.edge_curves{*uses.entry(ec.edge).or_default().entry(face.id).or_default()+=1;}
            }
        }
        let mut edges:BTreeMap<_,_>=brep.edges.iter().map(|e|(e.id,EdgeAttribute{
            faces:Vec::new(),topology:EdgeTopology::Unreferenced,uses:BTreeMap::new()
        })).collect();
        // CAD-IR is authoritative for incidence. Repeated oriented uses are
        // retained separately to distinguish a periodic seam from an open edge.
        for inc in brep.edge_incidence(){
            let attr=edges.get_mut(&inc.edge).ok_or("Incidence edge missing")?;
            attr.faces.extend(inc.faces);
        }
        let mut face_edges:BTreeMap<_,Vec<_>>=brep.faces.iter().map(|f|(f.id,Vec::new())).collect();
        let mut neighbours:BTreeMap<_,BTreeMap<_,Vec<_>>>=brep.faces.iter().map(|f|(f.id,BTreeMap::new())).collect();
        let mut pairs=BTreeMap::<(TopologyId,TopologyId),Vec<TopologyId>>::new();
        for (&edge,attr) in &mut edges{
            attr.faces.sort_unstable();attr.faces.dedup();
            attr.uses=uses.remove(&edge).unwrap_or_default();
            if attr.uses.keys().any(|f|!attr.faces.contains(f)){return Err("Edge-use incidence mismatch".into());}
            for face in &attr.faces{
                face_edges.get_mut(face).ok_or("Incidence face missing")?.push(edge);
            }
            attr.topology=match attr.faces.as_slice(){
                []=>EdgeTopology::Unreferenced,
                [f] if attr.uses.get(f)==Some(&2)=>EdgeTopology::Seam,
                [f] if attr.uses.get(f).copied().unwrap_or(0)>2=>EdgeTopology::NonManifold,
                [_]=>EdgeTopology::Boundary,
                [_,_] if attr.uses.values().any(|&count|count>1)=>EdgeTopology::NonManifold,
                [a,b]=>{
                    neighbours.get_mut(a).unwrap().entry(*b).or_default().push(edge);
                    neighbours.get_mut(b).unwrap().entry(*a).or_default().push(edge);
                    pairs.entry((*a,*b)).or_default().push(edge);
                    EdgeTopology::Manifold
                }
                _=>EdgeTopology::NonManifold,
            };
        }
        if !uses.is_empty(){return Err("Edge uses refer to missing edges".into());}
        let mut components=BTreeMap::new();let mut component=0;
        for &face in neighbours.keys(){
            if components.contains_key(&face){continue;}
            let mut stack=vec![face];
            while let Some(id)=stack.pop(){
                if components.contains_key(&id){continue;}
                components.insert(id,component);
                stack.extend(neighbours[&id].keys().copied());
            }
            component+=1;
        }
        Ok(Self{face_indices,edge_indices,vertex_indices,wire_indices,edges,face_edges,neighbours,pairs,components,
            dihedrals:BTreeMap::new(),source:DihedralSource::Unclassified})
    }
    pub fn face<'a>(&self,brep:&'a BRepTopology,id:TopologyId)->Option<&'a BRepFace>{
        brep.faces.get(*self.face_indices.get(&id)?).filter(|f|f.id==id)
    }
    pub fn edge<'a>(&self,brep:&'a BRepTopology,id:TopologyId)->Option<&'a BRepEdge>{
        brep.edges.get(*self.edge_indices.get(&id)?).filter(|e|e.id==id)
    }
    pub fn vertex<'a>(&self,brep:&'a BRepTopology,id:TopologyId)->Option<&'a BRepVertex>{
        brep.vertices.get(*self.vertex_indices.get(&id)?).filter(|v|v.id==id)
    }
    pub fn wire<'a>(&self,brep:&'a BRepTopology,id:TopologyId)->Option<&'a BRepWire>{
        brep.wires.get(*self.wire_indices.get(&id)?).filter(|w|w.id==id)
    }
    pub fn face_index(&self,id:TopologyId)->Option<usize>{self.face_indices.get(&id).copied()}
    pub fn edge_index(&self,id:TopologyId)->Option<usize>{self.edge_indices.get(&id).copied()}
    pub fn edges(&self)->&BTreeMap<TopologyId,EdgeAttribute>{&self.edges}
    pub fn edge_faces(&self,id:TopologyId)->&[TopologyId]{self.edges.get(&id).map_or(&[],|e|e.faces.as_slice())}
    pub fn face_edges(&self,id:TopologyId)->&[TopologyId]{self.face_edges.get(&id).map_or(&[],Vec::as_slice)}
    pub fn pairs(&self)->&BTreeMap<(TopologyId,TopologyId),Vec<TopologyId>>{&self.pairs}
    pub fn neighbours(&self)->&BTreeMap<TopologyId,BTreeMap<TopologyId,Vec<TopologyId>>>{&self.neighbours}
    pub fn components(&self)->&BTreeMap<TopologyId,usize>{&self.components}
    pub fn shared_edges(&self,a:TopologyId,b:TopologyId)->&[TopologyId]{
        self.pairs.get(&(a.min(b),a.max(b))).map_or(&[],Vec::as_slice)
    }
    pub fn source(&self)->DihedralSource{self.source}
    pub fn dihedrals(&self)->&BTreeMap<TopologyId,EdgeAdjacencyKind>{&self.dihedrals}
    pub fn set_dihedrals(&mut self,values:&BTreeMap<TopologyId,EdgeAdjacencyKind>,source:DihedralSource){
        self.dihedrals=self.edges.iter().filter_map(|(&id,e)|{
            (e.topology==EdgeTopology::Manifold).then(||(id,values.get(&id).copied().unwrap_or(EdgeAdjacencyKind::Unknown)))
        }).collect();
        self.source=source;
    }
    pub fn pair_kind(&self,a:TopologyId,b:TopologyId)->EdgeAdjacencyKind{
        let mut kinds=self.shared_edges(a,b).iter().map(|id|self.dihedrals.get(id).copied().unwrap_or(EdgeAdjacencyKind::Unknown));
        let Some(first)=kinds.next()else{return EdgeAdjacencyKind::Unknown;};
        if kinds.all(|k|k==first){first}else{EdgeAdjacencyKind::Unknown}
    }
    // Non-destructive induced subgraph: no mutation of the document graph.
    pub fn subgraph_components(&self,allowed:&BTreeSet<TopologyId>)->Vec<Vec<TopologyId>>{
        let mut seen=BTreeSet::new();let mut result=Vec::new();
        for &start in allowed{
            if !self.face_indices.contains_key(&start)||seen.contains(&start){continue;}
            let mut stack=vec![start];let mut group=Vec::new();
            while let Some(id)=stack.pop(){
                if !allowed.contains(&id)||!seen.insert(id){continue;}
                group.push(id);stack.extend(self.neighbours[&id].keys().copied());
            }
            group.sort_unstable();result.push(group);
        }
        result
    }
}
