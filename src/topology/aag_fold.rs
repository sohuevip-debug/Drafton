//! Non-destructive virtual suppression of native, validated transition faces.
//! Analysis Situs inspired graph view, NOT an OCCT defeaturing operation.
//! Synthetic arcs carry provenance, never a guessed dihedral or source edge ID.
use std::{collections::{BTreeMap,BTreeSet},sync::Arc};
use cad_ir::topology::{BRepTopology,CurveGeometry,TopologyId};
use crate::topology::brep_aag::{BrepAag,DihedralSource,EdgeTopology,SurfaceKind,AnalyticSurface};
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
/// A multi-host region is a hyperedge-like evidence record, not a
/// collection of synthetic pairwise edges. All IDs belong to the base AAG.
#[derive(Clone,Debug)]
pub struct JunctionEvidence{
    pub members:Vec<TopologyId>,
    pub corner_patches:Vec<TopologyId>,
    pub hosts:Vec<TopologyId>,
    pub host_contacts:Vec<Contact>,
    pub internal_seams:Vec<Contact>,
    pub boundary_edges:Vec<TopologyId>,
}
impl JunctionEvidence{
    pub fn feature(&self)->TopoGeomFeature{
        let anchor=self.members[0];
        let related=self.members.iter().copied().filter(|id|*id!=anchor)
            .chain(self.hosts.iter().copied()).collect();
        TopoGeomFeature{kind:TopoGeomFeatureKind::TransitionJunctionCandidate,
            entity_id:anchor,entity_kind:"Face",related_entity_ids:related,
            detail:format!("三宿主过渡面交汇候选：{} 个面，{} 个角部补片，{} 组宿主接触，{} 条内部接缝，{} 条真实闭合边界；源边 {:?}；仅拓扑证据，不抑制原始面、不生成虚拟边",
                self.members.len(),self.corner_patches.len(),self.host_contacts.len(),
                self.internal_seams.iter().map(|c|c.edges.len()).sum::<usize>(),
                self.boundary_edges.len(),self.boundary_edges.iter().map(|id|id.0).collect::<Vec<_>>())}
    }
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
    junctions:Vec<JunctionEvidence>,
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
    #[cfg(test)]
    pub fn from_native_transitions(base:Arc<BrepAag>,features:&[TopoGeomFeature])->Self{
        Self::build(base,features,Vec::new())
    }
    pub fn from_native_with_junctions(b:&BRepTopology,base:Arc<BrepAag>,features:&[TopoGeomFeature])->Self{
        let junctions=junction_evidence(b,&base,features);
        Self::build(base,features,junctions)
    }
    fn build(base:Arc<BrepAag>,features:&[TopoGeomFeature],junctions:Vec<JunctionEvidence>)->Self{
        let reserved:BTreeSet<_>=junctions.iter().flat_map(|j|j.members.iter().copied()).collect();
        let mut view=Self{base,hidden:BTreeSet::new(),bridges:BTreeMap::new(),
            virtual_neighbours:BTreeMap::new(),rejected:0,junctions};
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
        all_candidates.extend(reserved.iter().copied());
        for (kind,ids) in proposed{
            if ids.iter().any(|id|reserved.contains(id)||duplicate.contains(id)||membership.get(id).copied().unwrap_or(0)>1){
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
    pub fn junctions(&self)->&[JunctionEvidence]{&self.junctions}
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
    #[cfg(test)]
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
// Junction evidence is deliberately separate from pair suppression.
// A physical disk of native transition faces may meet three host faces;
// it does not imply a virtual clique between those hosts.
fn sub(a:[f64;3],b:[f64;3])->[f64;3]{std::array::from_fn(|i|a[i]-b[i])}
fn dot(a:[f64;3],b:[f64;3])->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
fn cross(a:[f64;3],b:[f64;3])->[f64;3]{[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]]}
fn norm(a:[f64;3])->f64{a[0].hypot(a[1]).hypot(a[2])}
fn unit(a:[f64;3])->Option<[f64;3]>{let n=norm(a);(n.is_finite()&&n>1e-14).then(||a.map(|x|x/n))}
#[derive(Clone,Copy)]
struct TrimEdge{ids:[TopologyId;2],p:[[f64;3];2],tol:f64,arc:Option<([f64;3],[f64;3],f64)>}
fn trim_edge(b:&BRepTopology,g:&BrepAag,id:TopologyId)->Option<TrimEdge>{
    let e=g.edge(b,id)?;let attr=g.edges().get(&id)?;
    if attr.topology!=EdgeTopology::Manifold||!attr.analytic_valid||e.is_closed||
        e.vertices.len()!=2||e.vertices[0]==e.vertices[1]{return None;}
    let ids=[e.vertices[0],e.vertices[1]];
    let vs=[g.vertex(b,ids[0])?,g.vertex(b,ids[1])?];
    if vs.iter().any(|v|!v.tolerance.is_finite()||v.tolerance<0.||v.point.0.iter().any(|x|!x.is_finite())){return None;}
    let p=vs.map(|v|v.point.0);
    let tol=4.*e.tolerance.max(vs[0].tolerance).max(vs[1].tolerance).max(1e-8);
    let chord=norm(sub(p[0],p[1]));
    if !tol.is_finite()||!chord.is_finite()||chord<=100.*tol{return None;}
    let span=e.range.end-e.range.start;
    if !span.is_finite()||span<=0.0||!e.tolerance.is_finite()||e.tolerance<0.0{return None;}
    let arc=match &e.curve{
        CurveGeometry::Line{origin,direction}=>{
            let d=unit(direction.0)?;
            if origin.0.iter().any(|v|!v.is_finite()){return None;}
            if p.iter().any(|v|norm(cross(sub(*v,origin.0),d))>tol)||
                (span-chord).abs()>tol{return None;}
            None
        }
        CurveGeometry::Circle{center,axis,radius, ..}=>{
            let a=unit(axis.0)?;
            if !radius.is_finite()||center.0.iter().any(|v|!v.is_finite())||*radius<=100.*tol||span<=1e-6||span>std::f64::consts::FRAC_PI_2+1e-6{return None;}
            let r=p.map(|v|sub(v,center.0));
            if r.iter().any(|v|dot(*v,a).abs()>tol||(norm(*v)-radius).abs()>tol)||
                (dot(unit(r[0])?,unit(r[1])?).clamp(-1.,1.).acos()-span).abs()>1e-6{return None;}
            Some((center.0,a,*radius))
        }
        _=>return None,
    };
    Some(TrimEdge{ids,p,tol,arc})
}

fn source_chain(b:&BRepTopology,g:&BrepAag,edges:&BTreeSet<TopologyId>,closed:bool)->bool{
    if edges.is_empty()||edges.len()>512{return false;}
    let mut graph=BTreeMap::<TopologyId,Vec<TopologyId>>::new();
    for &id in edges{
        let Some(e)=trim_edge(b,g,id)else{return false;};
        let [a,c]=e.ids;
        graph.entry(a).or_default().push(c);graph.entry(c).or_default().push(a);
    }
    if graph.values().any(|n|n.is_empty()||n.len()>2||n.len()==2&&n[0]==n[1]){return false;}
    let tips=graph.values().filter(|n|n.len()==1).count();
    if closed{if edges.len()<3||tips!=0{return false;}}
    else if tips!=2{return false;}
    let Some(&start)=graph.keys().next()else{return false;};
    let mut seen=BTreeSet::new();let mut stack=vec![start];
    while let Some(v)=stack.pop(){
        if seen.insert(v){stack.extend(graph[&v].iter().copied());}
    }
    seen.len()==graph.len()
}

// In-plane segment test with a conservative distance band. Collinear
// overlap and near touches of nonadjacent edges are not accepted.
pub(crate) fn segment_clear(a:[f64;2],b:[f64;2],c:[f64;2],d:[f64;2],t:f64)->bool{
    if !t.is_finite()||t<=0.0||[a,b,c,d].iter().flatten().any(|v|!v.is_finite()){return false;}
    let orient=|p:[f64;2],q:[f64;2],r:[f64;2]|(q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0]);
    let dist=|p:[f64;2],q:[f64;2],r:[f64;2]|{
        let v=[r[0]-q[0],r[1]-q[1]];let len=v[0].hypot(v[1]);
        if len<=t{return 0.;}
        let u=[v[0]/len,v[1]/len];
        let k=((p[0]-q[0])*u[0]+(p[1]-q[1])*u[1]).clamp(0.,len);
        (p[0]-q[0]-k*u[0]).hypot(p[1]-q[1]-k*u[1])
    };
    let [u,v,w,x]=[orient(a,b,c),orient(a,b,d),orient(c,d,a),orient(c,d,b)];
    if [u,v,w,x].iter().any(|x|!x.is_finite())||
        ((u>0.&&v<0.||u<0.&&v>0.)&&(w>0.&&x<0.||w<0.&&x>0.)){return false;}
    [dist(a,c,d),dist(b,c,d),dist(c,a,b),dist(d,a,b)].iter().all(|v|v.is_finite()&&*v>t)
}

#[cfg(test)]
#[test]
fn transition_segment_clearance_rejects_crossings_and_near_contacts(){
    assert!(segment_clear([0.,0.],[4.,0.],[1.,2.],[3.,2.],1e-6));
    assert!(!segment_clear([0.,0.],[4.,0.],[2.,-1.],[2.,1.],1e-6));
    assert!(!segment_clear([0.,0.],[4.,0.],[1.,1e-7],[3.,1e-7],1e-6));
    assert!(!segment_clear([0.,0.],[4.,0.],[1.,2.],[3.,2.],f64::NAN));
}
pub(crate) fn simple_polygon(p:&[[f64;2]],t:f64)->bool{
    if p.len()<3||p.len()>512||!t.is_finite()||t<=0.{return false;}
    let n=p.len();let mut area=0.;let origin=p[0];
    for i in 0..n{
        let a=p[i];let b=p[(i+1)%n];let c=p[(i+2)%n];
        let v=[b[0]-a[0],b[1]-a[1]];let w=[c[0]-b[0],c[1]-b[1]];
        let len=v[0].hypot(v[1]);let next=w[0].hypot(w[1]);
        if !len.is_finite()||!next.is_finite()||len<=100.*t||next<=100.*t{return false;}
        if (v[0]*w[1]-v[1]*w[0]).abs()<=t*len.max(next)&&v[0]*w[0]+v[1]*w[1]<0.{return false;}
        area+=(a[0]-origin[0])*(b[1]-origin[1])-(a[1]-origin[1])*(b[0]-origin[0]);
        for j in i+1..n{
            if j==i+1||i==0&&j==n-1{continue;}
            if !segment_clear(a,b,p[j],p[(j+1)%n],t){return false;}
        }
    }
    area.is_finite()&&area.abs()>200.*t*t
}

fn ordered_trim(b:&BRepTopology,g:&BrepAag,edges:&BTreeSet<TopologyId>)->Option<Vec<TrimEdge>>{
    let mut rows:Vec<_>=edges.iter().map(|id|trim_edge(b,g,*id)).collect::<Option<_>>()?;
    let mut degree=BTreeMap::new();
    for e in &rows{for id in e.ids{*degree.entry(id).or_insert(0usize)+=1;}}
    if degree.len()!=rows.len()||degree.values().any(|&n|n!=2){return None;}
    let mut out=vec![rows.pop()?];
    while !rows.is_empty(){
        let end=out.last()?.ids[1];
        let i=rows.iter().position(|v|v.ids.contains(&end))?;
        let mut e=rows.swap_remove(i);
        if e.ids[0]!=end{e.ids.swap(0,1);e.p.swap(0,1);}
        out.push(e);
    }
    if out.last()?.ids[1]!=out.first()?.ids[0]{return None;}
    Some(out)
}

// Exact planar straight loops and a bounded cylindrical chart: two axial
// generators and two minor circular trims. Other trimmed carriers require
// a future parametric chart verifier; no projected chord is used as an arc.
fn valid_patch_trim(b:&BRepTopology,g:&BrepAag,id:TopologyId,edges:&BTreeSet<TopologyId>)->bool{
    let Some(rows)=ordered_trim(b,g,edges)else{return false;};
    let Some(node)=g.nodes().get(&id)else{return false;};
    if !node.tolerance.is_finite()||node.tolerance<0.0||rows.iter().any(|e|!e.tol.is_finite()||e.tol<=0.0){return false;}
    let t=rows.iter().map(|e|e.tol).fold(4.*node.tolerance,f64::max);
    if !t.is_finite()||t<=0.0{return false;}
    match node.analytic{
        Some(AnalyticSurface::Plane{origin,normal})=>{
            if rows.iter().any(|e|e.arc.is_some()||e.p.iter().any(|v|dot(sub(*v,origin),normal).abs()>t)){return false;}
            let Some(x)=unit(sub(rows[0].p[1],rows[0].p[0]))else{return false;};
            let y=cross(normal,x);
            let p:Vec<_>=rows.iter().map(|e|{let d=sub(e.p[0],rows[0].p[0]);[dot(d,x),dot(d,y)]}).collect();
            simple_polygon(&p,t)
        }
        Some(AnalyticSurface::Cylinder{origin,axis,radius})=>{
            if rows.len()!=4||radius<=100.*t||rows.iter().filter(|e|e.arc.is_some()).count()!=2{return false;}
            let radial=|p:[f64;3]|{let d=sub(p,origin);let z=dot(d,axis);std::array::from_fn(|i|d[i]-axis[i]*z)};
            let z=|p:[f64;3]|dot(sub(p,origin),axis);
            let Some(x)=unit(radial(rows[0].p[0]))else{return false;};let y=cross(axis,x);
            let theta=|p:[f64;3]|{let r=radial(p);dot(r,y).atan2(dot(r,x))};
            let mut chart=Vec::new();let mut angle=0.;
            for (i,e) in rows.iter().enumerate(){
                if e.p.iter().any(|p|(norm(radial(*p))-radius).abs()>t){return false;}
                if e.arc.is_some()==rows[(i+1)%4].arc.is_some(){return false;}
                chart.push([angle*radius,z(e.p[0])]);
                let mut da=theta(e.p[1])-theta(e.p[0]);
                if da>std::f64::consts::PI{da-=std::f64::consts::TAU;}
                if da< -std::f64::consts::PI{da+=std::f64::consts::TAU;}
                if let Some((center,ca,r))=e.arc{
                    if norm(cross(ca,axis))>1e-6||norm(radial(center))>t||(r-radius).abs()>t||
                        (z(e.p[0])-z(e.p[1])).abs()>t||(z(center)-z(e.p[0])).abs()>t||da.abs()<=100.*t/radius{return false;}
                }else if da.abs()*radius>t||norm(cross(sub(e.p[1],e.p[0]),axis))>t{return false;}
                angle+=da;
            }
            angle.abs()*radius<=t&&simple_polygon(&chart,t)
        }
        _=>false,
    }
}

// Validate the actual shared trim on the external host as well as on
// the transition patch. Unsupported carriers are not treated as evidence.
fn host_accepts_trim(g:&BrepAag,host:TopologyId,e:TrimEdge)->bool{
    let Some(node)=g.nodes().get(&host)else{return false;};
    if !node.tolerance.is_finite()||node.tolerance<0.0||!e.tol.is_finite()||e.tol<=0.0{return false;}
    let t=e.tol.max(4.*node.tolerance);
    if !t.is_finite(){return false;}
    match node.analytic{
        Some(AnalyticSurface::Plane{origin,normal})=>{
            e.p.iter().all(|p|dot(sub(*p,origin),normal).abs()<=t)&&
                e.arc.is_none_or(|(c,a,_)|dot(sub(c,origin),normal).abs()<=t&&norm(cross(a,normal))<=1e-6)
        }
        Some(AnalyticSurface::Cylinder{origin,axis,radius})=>{
            let radial=|p:[f64;3]|norm(cross(sub(p,origin),axis));
            radius>100.*t&&e.p.iter().all(|p|(radial(*p)-radius).abs()<=t)&&
                match e.arc{
                    Some((c,a,r))=>radial(c)<=t&&norm(cross(a,axis))<=1e-6&&(r-radius).abs()<=t,
                    None=>norm(cross(sub(e.p[1],e.p[0]),axis))<=t,
                }
        }
        _=>false,
    }
}

// Euler characteristic and a single outer cycle are insufficient for
// a disk if an interior vertex has disconnected incident face fans.
fn vertex_fan_valid(faces:&BTreeSet<TopologyId>,links:&[(TopologyId,TopologyId)],boundary_degree:usize)->bool{
    if faces.is_empty()||!matches!(boundary_degree,0|2){return false;}
    let mut graph:BTreeMap<_,Vec<_>>=faces.iter().map(|&id|(id,Vec::new())).collect();
    for &(a,b) in links{
        if a==b||!faces.contains(&a)||!faces.contains(&b){return false;}
        graph.get_mut(&a).unwrap().push(b);graph.get_mut(&b).unwrap().push(a);
    }
    if faces.len()==1{return boundary_degree==2&&links.is_empty();}
    if graph.values().any(|n|n.is_empty()||n.len()>2){return false;}
    let tips=graph.values().filter(|n|n.len()==1).count();
    if tips!=boundary_degree{return false;}
    let mut seen=BTreeSet::new();let mut stack=vec![*faces.iter().next().unwrap()];
    while let Some(id)=stack.pop(){if seen.insert(id){stack.extend(graph[&id].iter().copied());}}
    seen==*faces
}

pub(crate) fn patch_vertex_fans(b:&BRepTopology,g:&BrepAag,members:&BTreeSet<TopologyId>,
    edges:&BTreeSet<TopologyId>,boundary:&BTreeSet<TopologyId>)->bool{
    let mut incident=BTreeMap::<TopologyId,BTreeSet<TopologyId>>::new();
    let mut links=BTreeMap::<TopologyId,Vec<(TopologyId,TopologyId)>>::new();
    let mut degree=BTreeMap::<TopologyId,usize>::new();
    for &id in edges{
        let Some(e)=g.edge(b,id)else{return false;};
        let faces:Vec<_>=g.edge_faces(id).iter().copied().filter(|f|members.contains(f)).collect();
        let is_boundary=boundary.contains(&id);
        if faces.len()!=(if is_boundary{1}else{2}){return false;}
        for &v in &e.vertices{
            incident.entry(v).or_default().extend(faces.iter().copied());
            if is_boundary{*degree.entry(v).or_default()+=1;}
            else{links.entry(v).or_default().push((faces[0],faces[1]));}
        }
    }
    incident.iter().all(|(v,faces)|vertex_fan_valid(faces,
        links.get(v).map_or(&[][..],Vec::as_slice),degree.get(v).copied().unwrap_or(0)))
}

/// Report bounded three-host transition junctions without hiding any face.
/// Native candidate labels are necessary but not sufficient: verify each
/// source wire, ownership, internal seams, disk boundary and host chains.
#[cfg(test)]
pub fn junction_candidates(b:&BRepTopology,g:&BrepAag,features:&[TopoGeomFeature])->Vec<TopoGeomFeature>{
    junction_evidence(b,g,features).iter().map(JunctionEvidence::feature).collect()
}
pub fn junction_evidence(b:&BRepTopology,g:&BrepAag,features:&[TopoGeomFeature])->Vec<JunctionEvidence>{
    if g.source()!=DihedralSource::Occt{return Vec::new();}
    let mut all=BTreeSet::new();let mut pieces=BTreeMap::<TopologyId,Piece>::new();let mut invalid=BTreeSet::new();
    for f in features{
        let Some(kind)=single_kind(f.kind)else{continue;};
        all.insert(f.entity_id);
        if f.entity_kind!="Face"||f.related_entity_ids.len()!=2{invalid.insert(f.entity_id);continue;}
        let mut hosts=[f.related_entity_ids[0],f.related_entity_ids[1]];hosts.sort_unstable();
        if hosts[0]==hosts[1]||hosts.contains(&f.entity_id)||pieces.insert(f.entity_id,Piece{kind,hosts}).is_some(){
            invalid.insert(f.entity_id);
        }
    }
    if all.len()>20_000{return Vec::new();}
    // Only a triangular planar patch with three native neighbours,
    // each having a different host pair in the same three-host set.
    let near:BTreeSet<_>=pieces.keys().filter_map(|id|g.neighbours().get(id))
        .flat_map(|n|n.keys().copied()).filter(|id|!all.contains(id)).collect();
    if near.len()>40_000{return Vec::new();}
    let mut patches=BTreeSet::new();
    for id in near{
        if !clean_closed_face(g,id)||g.nodes()[&id].surface!=SurfaceKind::Plane{continue;}
        let Some(n)=g.neighbours().get(&id)else{continue;};
        if n.len()!=3||g.face_edges(id).len()!=3{continue;}
        let mut hosts=BTreeSet::new();let mut pairs=BTreeSet::new();
        let mut valid=true;
        for (&other,edges) in n{
            let Some(p)=pieces.get(&other)else{valid=false;break;};
            if invalid.contains(&other)||!same_owner(g,id,other)||edges.len()!=1||
                !matches!(g.pair_kind(id,other),EdgeAdjacencyKind::Smooth|EdgeAdjacencyKind::Convex|EdgeAdjacencyKind::Concave){
                valid=false;break;
            }
            hosts.extend(p.hosts);pairs.insert(p.hosts);
        }
        if valid&&hosts.len()==3&&pairs.len()==3{patches.insert(id);}
    }
    all.extend(patches.iter().copied());
    let mut out=Vec::new();
    for ids in g.subgraph_components(&all){
        if ids.len()<2||ids.len()>32||ids.iter().any(|id|invalid.contains(id)){continue;}
        let members:BTreeSet<_>=ids.iter().copied().collect();
        let verify=||->Option<JunctionEvidence>{
            let anchor=*ids.first()?;
            let corner_patches:Vec<_>=ids.iter().copied().filter(|id|patches.contains(id)).collect();
            if corner_patches.len()>1{return None;}
            let mut hosts=BTreeSet::new();let mut pairs=BTreeSet::new();
            let mut contacts=BTreeMap::<TopologyId,BTreeSet<TopologyId>>::new();
            let mut boundary=BTreeSet::new();let mut seams=BTreeSet::new();
            let mut patch_edges=BTreeSet::new();let mut vertices=BTreeSet::new();
            let mut host_contacts=Vec::new();let mut internal_seams=Vec::new();
            for &id in &ids{
                let piece=pieces.get(&id);
                if !clean_closed_face(g,id)||!same_owner(g,id,anchor){return None;}
                let node=g.nodes().get(&id)?;
                if let Some(piece)=piece{
                    if !matches!((piece.kind,node.surface),(TransitionKind::Chamfer,SurfaceKind::Plane)|
                        (TransitionKind::Fillet,SurfaceKind::Cylinder)){return None;}
                }else if !patches.contains(&id)||node.surface!=SurfaceKind::Plane{return None;}
                let face=g.face(b,id)?;
                if face.wires.len()!=1||face.wire_roles.as_slice()!=[cad_ir::topology::WireRole::Outer]{return None;}
                let wire=g.wire(b,face.wires[0])?;
                let es:BTreeSet<_>=wire.edges.iter().copied().collect();
                if !wire.is_closed||es.len()!=wire.edges.len()||es!=g.face_edges(id).iter().copied().collect()||
                    !source_chain(b,g,&es,true)||!valid_patch_trim(b,g,id,&es){return None;}
                patch_edges.extend(es.iter().copied());
                for &edge in &es{vertices.extend(g.edge(b,edge)?.vertices.iter().copied());}
                if let Some(piece)=piece{
                pairs.insert(piece.hosts);hosts.extend(piece.hosts);
                let mut sharp=None;
                for host in piece.hosts{
                    if all.contains(&host)||!clean_closed_face(g,host)||!same_owner(g,id,host){return None;}
                    let edges=g.shared_edges(id,host);
                    let kind=g.pair_kind(id,host);
                    if !all_native(g,edges,kind)||match piece.kind{
                        TransitionKind::Fillet=>kind!=EdgeAdjacencyKind::Smooth,
                        TransitionKind::Chamfer=>!matches!(kind,EdgeAdjacencyKind::Convex|EdgeAdjacencyKind::Concave)||
                            sharp.is_some_and(|k|k!=kind)
                    }{return None;}
                    sharp=Some(kind);
                    for &edge in edges{
                        if !host_accepts_trim(g,host,trim_edge(b,g,edge)?)||!boundary.insert(edge){return None;}
                        contacts.entry(host).or_default().insert(edge);
                    }
                    host_contacts.push(Contact{transition:id,neighbor:host,edges:edges.to_vec()});
                }
                }
                for (&other,edges) in g.neighbours().get(&id)?{
                    if piece.is_some_and(|p|p.hosts.contains(&other)){continue;}
                    if !members.contains(&other)||!same_owner(g,id,other){return None;}
                    for &edge in edges{
                        if !es.contains(&edge)||g.dihedrals().get(&edge).is_none_or(|k|
                            !matches!(k,EdgeAdjacencyKind::Smooth|EdgeAdjacencyKind::Convex|EdgeAdjacencyKind::Concave)){return None;}
                        seams.insert(edge);
                    }
                    if id<other{internal_seams.push(Contact{transition:id,neighbor:other,edges:edges.to_vec()});}
                }
            }
            if hosts.len()!=3||pairs.len()<2||seams.is_empty()||!boundary.is_disjoint(&seams)||
                patch_edges!=boundary.union(&seams).copied().collect()||
                vertices.len()+ids.len()!=patch_edges.len()+1||
                !source_chain(b,g,&boundary,true)||
                !patch_vertex_fans(b,g,&members,&patch_edges,&boundary)||
                contacts.values().any(|edges|!source_chain(b,g,edges,false)){return None;}
            Some(JunctionEvidence{members:ids.clone(),corner_patches,hosts:hosts.into_iter().collect(),
                host_contacts,internal_seams,boundary_edges:boundary.into_iter().collect()})
        };
        if let Some(hit)=verify(){out.push(hit);}
    }
    out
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
    #[test]
    fn planar_boundary_rejects_crossing_overlap_and_degenerate_area(){
        let t=1e-7;
        assert!(simple_polygon(&[[0.,0.],[4.,0.],[4.,4.],[0.,4.]],t));
        assert!(simple_polygon(&[[0.,0.],[2.,0.],[4.,0.],[4.,4.],[0.,4.]],t));
        assert!(simple_polygon(&[[0.,0.],[4.,0.],[4.,4.],[2.,2.],[0.,4.]],t));
        assert!(!simple_polygon(&[[0.,0.],[4.,4.],[0.,4.],[4.,0.]],t));
        assert!(!simple_polygon(&[[0.,0.],[4.,0.],[2.,0.],[2.,4.],[0.,4.]],t));
        assert!(!simple_polygon(&[[0.,0.],[4.,0.],[8.,0.]],t));
        assert!(!simple_polygon(&[[0.,0.],[4.,0.],[4.,4.],[2.,0.00000001],[0.,4.]],t));
    }
    #[test]
    fn cylindrical_trim_requires_true_generators_and_minor_arcs(){
        use crate::machining::test_support::Builder;
        let mut b=Builder::new();
        // Closed quarter-cylinder sector, two axial generators and two
        // genuine quarter arcs on the cylindrical carrier.
        let (o,a,c)=([0,0,0],[4,0,0],[0,4,0]);
        let (u,v,w)=([0,0,6],[4,0,6],[0,4,6]);
        b.face(1,[0.,0.,1.],&[vec![o,a,c]]);
        b.face(2,[0.,0.,1.],&[vec![u,v,w]]);
        b.face(3,[0.,1.,0.],&[vec![o,u,v,a]]);
        b.face(4,[1.,0.,0.],&[vec![o,c,w,u]]);
        b.face(5,[1.,1.,0.],&[vec![a,v,w,c]]);
        let mut b=b.finish();
        let initial=BrepAag::index(&b).unwrap();
        b.faces.iter_mut().find(|f|f.id==TopologyId(5)).unwrap().surface=
            SurfaceGeometry::Cylinder{origin:Point3([0.;3]),axis:Direction3([0.,0.,1.]),radius:4.};
        let arcs=[initial.shared_edges(TopologyId(1),TopologyId(5))[0],
            initial.shared_edges(TopologyId(2),TopologyId(5))[0]];
        for (id,z) in arcs.into_iter().zip([0.,6.]){
            let e=b.edges.iter_mut().find(|e|e.id==id).unwrap();
            e.curve=CurveGeometry::Circle{center:Point3([0.,0.,z]),axis:Direction3([0.,0.,1.]),radius:4., ref_dir: None};
            e.range=ParameterRange{start:0.,end:std::f64::consts::FRAC_PI_2};
        }
        let g=BrepAag::index(&b).unwrap();
        assert!(g.edges().values().all(|e|e.topology==EdgeTopology::Manifold));
        let edges=g.face_edges(TopologyId(5)).iter().copied().collect();
        assert!(source_chain(&b,&g,&edges,true));
        assert!(valid_patch_trim(&b,&g,TopologyId(5),&edges));
        let arc=trim_edge(&b,&g,arcs[0]).unwrap();
        assert!(host_accepts_trim(&g,TopologyId(1),arc));
        assert!(!host_accepts_trim(&g,TopologyId(2),arc));
        assert!(host_accepts_trim(&g,TopologyId(5),arc));
        let mut bad=b.clone();
        bad.edges.iter_mut().find(|e|e.id==arcs[0]).unwrap().range.end=3.*std::f64::consts::FRAC_PI_2;
        let bad_g=BrepAag::index(&bad).unwrap();
        assert!(!source_chain(&bad,&bad_g,&edges,true));
        let mut bad=b.clone();
        let e=bad.edges.iter_mut().find(|e|e.id==arcs[0]).unwrap();
        e.curve=CurveGeometry::Line{origin:Point3([4.,0.,0.]),direction:Direction3([-1.,1.,0.])};
        e.range=ParameterRange{start:0.,end:32_f64.sqrt()};
        let bad_g=BrepAag::index(&bad).unwrap();
        assert!(!valid_patch_trim(&bad,&bad_g,TopologyId(5),&edges));
        let mut bad=b.clone();
        bad.faces.iter_mut().find(|f|f.id==TopologyId(5)).unwrap().surface=
            SurfaceGeometry::Cylinder{origin:Point3([0.;3]),axis:Direction3([0.,0.,1.]),radius:5.};
        let bad_g=BrepAag::index(&bad).unwrap();
        assert!(!valid_patch_trim(&bad,&bad_g,TopologyId(5),&edges));
    }
    #[test]
    fn triangular_corner_patch_preserves_structured_region_and_blocks_pair_folding(){
        use crate::machining::test_support::Builder;
        let mut b=Builder::new();
        let o=[0,0,0];let a=[4,0,0];let c=[0,4,0];let d=[0,0,4];
        let ac=[2,2,0];let cd=[0,2,2];let da=[2,0,2];
        b.face(1,[0.,0.,1.],&[vec![o,a,ac,c]]);
        b.face(2,[0.,1.,0.],&[vec![o,d,da,a]]);
        b.face(3,[1.,0.,0.],&[vec![o,c,cd,d]]);
        b.face(4,[1.,1.,1.],&[vec![a,da,ac]]);
        b.face(5,[1.,1.,1.],&[vec![c,ac,cd]]);
        b.face(6,[1.,1.,1.],&[vec![d,cd,da]]);
        b.face(7,[1.,1.,1.],&[vec![ac,da,cd]]);
        let b=b.finish();let mut g=BrepAag::index(&b).unwrap();
        let labels:BTreeMap<_,_>=g.edges().iter().map(|(&id,e)|
            (id,if e.faces.iter().all(|f|f.0>=4){Smooth}else{Convex})).collect();
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let fs:Vec<_>=[(4,1,2),(5,1,3),(6,2,3)].into_iter().map(|(id,a,c)|
            TopoGeomFeature{kind:TopoGeomFeatureKind::ChamferTransitionFace,entity_id:TopologyId(id),
                entity_kind:"Face",related_entity_ids:vec![TopologyId(a),TopologyId(c)],detail:String::new()}).collect();
        let fold=FoldedAag::from_native_with_junctions(&b,Arc::new(g.clone()),&fs);
        assert_eq!(fold.junctions().len(),1);
        let j=&fold.junctions()[0];
        assert_eq!(j.members,vec![TopologyId(4),TopologyId(5),TopologyId(6),TopologyId(7)]);
        assert_eq!(j.corner_patches,vec![TopologyId(7)]);
        assert_eq!(j.hosts,vec![TopologyId(1),TopologyId(2),TopologyId(3)]);
        assert_eq!(j.host_contacts.len(),6);
        assert_eq!(j.internal_seams.len(),3);
        assert_eq!(j.boundary_edges.len(),6);
        assert!(fold.hidden().is_empty()&&fold.bridges().is_empty());
        assert!(j.feature().detail.contains("1 个角部补片"));
        assert!(junction_evidence(&b,&g,&fs[..2]).is_empty());
        let seam=g.shared_edges(TopologyId(7),TopologyId(4))[0];
        let mut wrong=labels.clone();wrong.insert(seam,EdgeAdjacencyKind::Unknown);
        g.set_dihedrals(&wrong,DihedralSource::Occt);
        assert!(junction_evidence(&b,&g,&fs).is_empty());
        let mut bad=b.clone();
        bad.faces.iter_mut().find(|f|f.id==TopologyId(7)).unwrap().surface=
            SurfaceGeometry::Plane{origin:Point3([0.;3]),normal:Direction3([1.,0.,0.])};
        let mut bad_g=BrepAag::index(&bad).unwrap();
        bad_g.set_dihedrals(&labels,DihedralSource::Occt);
        assert!(junction_evidence(&bad,&bad_g,&fs).is_empty());
    }
    #[test]
    fn junction_vertex_fans_reject_pinched_and_branched_local_topology(){
        let f: BTreeSet<_>=[1,2,3,4].into_iter().map(TopologyId).collect();
        let e=|a,b|(TopologyId(a),TopologyId(b));
        assert!(vertex_fan_valid(&f,&[e(1,2),e(2,3),e(3,4)],2));
        assert!(vertex_fan_valid(&f,&[e(1,2),e(2,3),e(3,4),e(4,1)],0));
        assert!(!vertex_fan_valid(&f,&[e(1,2),e(1,2),e(3,4),e(3,4)],0));
        assert!(!vertex_fan_valid(&f,&[e(1,2),e(1,3),e(1,4)],2));
        assert!(!vertex_fan_valid(&f,&[e(1,2),e(2,3),e(3,4)],0));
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
