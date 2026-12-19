//! Typed axial profiles composed exclusively of native material-side evidence.
//! A profile is a verified geometric chain, not a machining operation.
use std::collections::{BTreeMap,BTreeSet};
use cad_ir::topology::{BRepTopology,CurveGeometry,TopologyId};
use crate::topology::brep_aag::{BrepAag,EdgeTopology,SurfaceKind};
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Side{External,Internal}
#[derive(Clone,Copy,Debug,PartialEq)]
pub enum Shape{Cylinder,Cone,Round{root:f64,minor:f64}}
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Terminal{Unknown,Open,FlatBottom,Disk(TopologyId)}
#[derive(Clone,Debug)]
pub struct Stage{
    pub face:TopologyId,pub side:Side,pub shape:Shape,
    pub ends:[[f64;3];2],pub radii:[f64;2],pub tolerance:f64,
    pub terminal:[Terminal;2],
}
pub type End=(usize,usize);
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum Joint{Rim(TopologyId),Shoulder(TopologyId)}
#[derive(Clone,Debug)]
pub struct Profile{
    pub order:Vec<End>,pub joints:Vec<Joint>,pub terminals:[Terminal;2],
    pub axis:[f64;3],pub length:f64,pub diameter_range:[f64;2],
}
fn sub(a:[f64;3],b:[f64;3])->[f64;3]{std::array::from_fn(|i|a[i]-b[i])}
fn dot(a:[f64;3],b:[f64;3])->f64{a.iter().zip(b).map(|(x,y)|x*y).sum()}
fn norm(v:[f64;3])->f64{v[0].hypot(v[1]).hypot(v[2])}
fn unit(v:[f64;3])->Option<[f64;3]>{let n=norm(v);(n.is_finite()&&n>0.0).then(||v.map(|x|x/n))}
fn axis(s:&Stage)->Option<[f64;3]>{unit(sub(s.ends[1],s.ends[0]))}
fn positive(x:f64)->bool{x.is_finite()&&x>0.0}
fn valid(s:&Stage)->bool{
    if !positive(s.tolerance)||!s.radii.iter().all(|&r|positive(r))||
        s.ends.iter().flatten().any(|v|!v.is_finite()){return false;}
    let length=norm(sub(s.ends[1],s.ends[0]));
    let t=s.tolerance*4.0;
    if !positive(length)||t>=length.min(s.radii[0]).min(s.radii[1])*0.02{return false;}
    match s.shape{
        Shape::Cylinder=>(s.radii[0]-s.radii[1]).abs()<=t,
        Shape::Cone=>s.side==Side::External&&(s.radii[0]-s.radii[1]).abs()>t,
        Shape::Round{root,minor}=>{
            let depth=match s.side{Side::External=>s.radii[0]-root,Side::Internal=>root-s.radii[0]};
            positive(root)&&positive(minor)&&(s.radii[0]-s.radii[1]).abs()<=t&&depth>t&&
                depth<=minor+t&&((minor-depth).hypot(length*0.5)-minor).abs()<=t
        },
    }
}
fn clean(g:&BrepAag,id:TopologyId)->bool{
    g.nodes().get(&id).is_some_and(|n|n.closed_solid&&n.analytic.is_some()&&n.solids.len()==1&&n.shells.len()==1)&&
        !g.face_edges(id).is_empty()&&g.face_edges(id).iter().all(|e|matches!(g.edges()[e].topology,EdgeTopology::Manifold|EdgeTopology::Seam))
}
fn owner(g:&BrepAag,a:TopologyId,b:TopologyId)->bool{
    let (Some(x),Some(y))=(g.nodes().get(&a),g.nodes().get(&b))else{return false;};
    x.solids.len()==1&&x.shells.len()==1&&x.solids==y.solids&&x.shells==y.shells
}
fn rim_matches(brep:&BRepTopology,g:&BrepAag,id:TopologyId,s:&Stage,end:usize)->bool{
    let Some(edge)=g.edge(brep,id)else{return false;};
    let CurveGeometry::Circle{center,axis:normal,radius, ..}=&edge.curve else{return false;};
    let Some(a)=axis(s)else{return false;};let Some(b)=unit(normal.0)else{return false;};
    let t=s.tolerance.max(edge.tolerance)*4.0;
    if !positive(t)||end>1||!positive(s.radii[end])||center.0.iter().any(|v|!v.is_finite()){return false;}
    g.edges().get(&id).is_some_and(|e|e.topology==EdgeTopology::Manifold&&e.analytic_valid)&&
        edge.is_closed&&edge.tolerance.is_finite()&&edge.tolerance>=0.0&&t<s.radii[end]*0.02&&
        radius.is_finite()&&(*radius-s.radii[end]).abs()<=t&&
        (dot(a,b).abs()-1.0).abs()<=1.0e-8&&norm(sub(center.0,s.ends[end]))<=t&&
        edge.range.start.is_finite()&&edge.range.end.is_finite()&&
        ((edge.range.end-edge.range.start).abs()-std::f64::consts::TAU).abs()<=1.0e-6
}
fn compatible(a:&Stage,e:usize,b:&Stage,f:usize,shoulder:bool)->bool{
    if !valid(a)||!valid(b)||e>1||f>1||a.face==b.face||a.side!=b.side||
        a.terminal[e]!=Terminal::Unknown||b.terminal[f]!=Terminal::Unknown{return false;}
    let (Some(x),Some(y))=(axis(a),axis(b))else{return false;};
    let t=a.tolerance.max(b.tolerance)*4.0;
    if !positive(t)||t>=a.radii[e].min(b.radii[f])*0.02{return false;}
    let x=x.map(|v|if e==0{-v}else{v});let y=y.map(|v|if f==0{-v}else{v});
    if norm(sub(a.ends[e],b.ends[f]))>t||dot(x,y)>-1.0+1.0e-8{return false;}
    if shoulder{(a.radii[e]-b.radii[f]).abs()>t}
    else{(a.radii[e]-b.radii[f]).abs()<=t}
}
/// Shoulder inputs have already passed the native annular-wire verifier.
/// Recheck both shared rims and owners before admitting the connection.
pub fn assemble(brep:&BRepTopology,g:&BrepAag,stages:&[Stage],shoulders:&[(End,End,TopologyId)])->Vec<Profile>{
    let by_id:BTreeMap<_,_>=stages.iter().enumerate().map(|(i,s)|(s.face,i)).collect();
    if by_id.len()!=stages.len(){return Vec::new();}
    let admitted:Vec<_>=stages.iter().map(|s|valid(s)&&clean(g,s.face)&&
        g.nodes()[&s.face].surface==match s.shape{Shape::Cylinder=>SurfaceKind::Cylinder,Shape::Cone=>SurfaceKind::Cone,Shape::Round{..}=>SurfaceKind::Torus}).collect();
    let mut links=Vec::new();
    for (i,a) in stages.iter().enumerate(){
        if !admitted[i]{continue;}
        for (&id,edges) in &g.neighbours()[&a.face]{
            let Some(&j)=by_id.get(&id)else{continue;};
            if j<=i||!admitted[j]||edges.len()!=1||!owner(g,a.face,id){continue;}
            let b=&stages[j];let rim=edges[0];
            let candidates:Vec<_>=(0..2).flat_map(|e|(0..2).map(move |f|(e,f)))
                .filter(|&(e,f)|compatible(a,e,b,f,false)&&rim_matches(brep,g,rim,a,e)&&rim_matches(brep,g,rim,b,f)).collect();
            if candidates.len()==1{let (e,f)=candidates[0];links.push(((i,e),(j,f),Joint::Rim(rim)));}
        }
    }
    for &(a,b,face) in shoulders{
        if a.0>=stages.len()||b.0>=stages.len()||!admitted[a.0]||!admitted[b.0]||a.1>1||b.1>1||
            !clean(g,face)||g.nodes()[&face].surface!=SurfaceKind::Plane{continue;}
        let x=&stages[a.0];let y=&stages[b.0];
        if !owner(g,x.face,face)||!owner(g,y.face,face)||!compatible(x,a.1,y,b.1,true){continue;}
        let e=g.shared_edges(x.face,face);let f=g.shared_edges(y.face,face);
        if e.len()==1&&f.len()==1&&e[0]!=f[0]&&rim_matches(brep,g,e[0],x,a.1)&&rim_matches(brep,g,f[0],y,b.1){
            links.push((a,b,Joint::Shoulder(face)));
        }
    }
    // Check disk references independently; do not use an arbitrary cap ID.
    let mut stages=stages.to_vec();
    for (i,s) in stages.iter_mut().enumerate(){
        if !admitted[i]{s.terminal=[Terminal::Unknown;2];continue;}
        for end in 0..2{
            if let Terminal::Disk(id)=s.terminal[end]{
                let rims=g.shared_edges(s.face,id);
                if s.side!=Side::External||!clean(g,id)||!owner(g,s.face,id)||g.nodes()[&id].surface!=SurfaceKind::Plane||
                    rims.len()!=1||!rim_matches(brep,g,rims[0],s,end){
                    s.terminal[end]=Terminal::Unknown;
                }
            }
        }
    }
    assemble_links(&stages,&links)
}
fn terminal_ok(side:Side,t:Terminal)->bool{
    match side{Side::External=>matches!(t,Terminal::Disk(_)),Side::Internal=>matches!(t,Terminal::Open|Terminal::FlatBottom)}
}
fn assemble_links(stages:&[Stage],links:&[(End,End,Joint)])->Vec<Profile>{
    let mut graph=BTreeMap::<End,Vec<(End,Joint)>>::new();
    for &(a,b,j) in links{
        if a.0>=stages.len()||b.0>=stages.len()||!compatible(&stages[a.0],a.1,&stages[b.0],b.1,matches!(j,Joint::Shoulder(_))){continue;}
        graph.entry(a).or_default().push((b,j));graph.entry(b).or_default().push((a,j));
    }
    let mut used=BTreeSet::new();let mut result=Vec::new();
    for (i,start) in stages.iter().enumerate(){
        if !valid(start){continue;}
        for entry in 0..2{
            let first=start.terminal[entry];
            if used.contains(&i)||graph.contains_key(&(i,entry))||!terminal_ok(start.side,first){continue;}
            if start.side==Side::Internal&&first!=Terminal::Open{continue;}
            let mut current=(i,entry);let mut order=Vec::new();let mut joints=Vec::new();let mut visited=BTreeSet::new();
            let last=loop{
                let s=&stages[current.0];
                if !valid(s)||s.side!=start.side||used.contains(&current.0)||!visited.insert(current.0){break None;}
                order.push(current);
                let end=(current.0,1-current.1);
                match graph.get(&end){
                    None=>break terminal_ok(s.side,s.terminal[end.1]).then_some(s.terminal[end.1]),
                    Some(v) if v.len()==1=>{
                        let (next,j)=v[0];
                        if graph.get(&next).map_or(0,Vec::len)!=1||joints.contains(&j){break None;}
                        joints.push(j);current=next;
                    }
                    _=>break None,
                }
            };
            let Some(last)=last else{continue;};
            if order.len()<2||!order.iter().any(|&(j,_)|stages[j].shape==Shape::Cylinder)||
                !order.iter().any(|&(j,_)|stages[j].shape!=Shape::Cylinder)||
                matches!((first,last),(Terminal::Disk(a),Terminal::Disk(b)) if a==b){continue;}
            let mut terminals=[first,last];
            // Stable orientation for two-ended profiles; blind profiles begin at the mouth.
            let a=stages[order[0].0].ends[order[0].1];
            let &(j,e)=order.last().unwrap();let b=stages[j].ends[1-e];
            let reverse=terminals[1]!=Terminal::FlatBottom&&a.iter().zip(b).find_map(|(x,y)|{
                let cmp=x.total_cmp(&y);(cmp!=std::cmp::Ordering::Equal).then_some(cmp==std::cmp::Ordering::Greater)
            }).unwrap_or(false);
            if reverse{order.reverse();for end in &mut order{end.1=1-end.1;}joints.reverse();terminals.reverse();}
            let origin=stages[order[0].0].ends[order[0].1];
            let &(j,e)=order.last().unwrap();let finish=stages[j].ends[1-e];
            let Some(d)=unit(sub(finish,origin))else{continue;};
            let length=norm(sub(finish,origin));
            let tolerance=order.iter().map(|&(j,_)|stages[j].tolerance*4.0).fold(0.0_f64,f64::max);
            if !length.is_finite()||!tolerance.is_finite()||length<=tolerance{continue;}
            let mut prior=0.0;let mut prior_tol=0.0_f64;let mut lo=f64::INFINITY;let mut hi=0.0_f64;let mut ok=true;
            for &(j,e) in &order{
                let s=&stages[j];let a=sub(s.ends[e],origin);let b=sub(s.ends[1-e],origin);
                let za=dot(a,d);let zb=dot(b,d);
                let radial=|v:[f64;3],z:f64|norm(std::array::from_fn(|i|v[i]-d[i]*z));
                // Global axis and interval checks prevent incremental drift.
                let local_tolerance=s.tolerance*4.0;
                if (za-prior).abs()>local_tolerance.max(prior_tol)||zb-za<=local_tolerance||radial(a,za)>local_tolerance||radial(b,zb)>local_tolerance||
                    (dot(axis(s).unwrap(),d).abs()-1.0).abs()>1.0e-8{ok=false;break;}
                prior=zb;prior_tol=local_tolerance;
                for r in s.radii.into_iter().chain(match s.shape{Shape::Round{root,..}=>Some(root),_=>None}){
                    lo=lo.min(r);hi=hi.max(r);
                }
            }
            if !ok||!positive(length)||!positive(lo)||!positive(hi)||!positive(2.0*hi)||(prior-length).abs()>tolerance{continue;}
            used.extend(order.iter().map(|&(j,_)|j));
            result.push(Profile{order,joints,terminals,axis:d,length,diameter_range:[2.0*lo,2.0*hi]});
        }
    }
    result
}
#[cfg(test)]
mod tests{
    use super::*;
    fn stage(id:u64,z:[f64;2],r:[f64;2],shape:Shape,terminal:[Terminal;2])->Stage{
        Stage{face:TopologyId(id),side:Side::External,shape,ends:z.map(|v|[0.0,0.0,v]),radii:r,tolerance:1e-7,terminal}
    }
    fn fixture()->(Vec<Stage>,Vec<(End,End,Joint)>){
        use Terminal::*;
        (vec![stage(1,[0.0,5.0],[4.0;2],Shape::Cylinder,[Disk(TopologyId(20)),Unknown]),
              stage(2,[5.0,7.0],[4.0,2.0],Shape::Cone,[Unknown;2]),
              stage(3,[7.0,10.0],[2.0;2],Shape::Cylinder,[Unknown,Disk(TopologyId(21))])],
         vec![((0,1),(1,0),Joint::Rim(TopologyId(10))),((1,1),(2,0),Joint::Rim(TopologyId(11)))])
    }
    #[test]
    fn mixed_profile_requires_contiguous_same_axis_and_two_real_terminals(){
        let (mut s,l)=fixture();
        let p=assemble_links(&s,&l);
        assert_eq!(p.len(),1);assert_eq!(p[0].length,10.0);assert_eq!(p[0].diameter_range,[4.0,8.0]);
        assert!(assemble_links(&s,&l[..1]).is_empty());
        s[2].ends[0][0]=0.1;assert!(assemble_links(&s,&l).is_empty());
        s[2].ends[0][0]=0.0;s[2].terminal[1]=Terminal::Unknown;
        assert!(assemble_links(&s,&l).is_empty());
    }
    #[test]
    fn rejects_axial_gap_and_overlap(){
        let (mut s,l)=fixture();
        s[2].ends[0][2]+=1e-3;
        assert!(assemble_links(&s,&l).is_empty());
        s[2].ends[0][2]-=2e-3;
        assert!(assemble_links(&s,&l).is_empty());
    }
    #[test]
    fn rejects_unresolved_radial_joint(){
        let (mut s,l)=fixture();
        s[2].radii=[2.01;2];
        assert!(assemble_links(&s,&l).is_empty());
    }
    #[test]
    fn rejects_mixed_material_side(){
        let (mut s,l)=fixture();
        s[2].side=Side::Internal;
        assert!(assemble_links(&s,&l).is_empty());
    }
    #[test]
    fn reverse_axis_and_round_root_are_preserved(){
        let (mut s,mut l)=fixture();
        s[1].shape=Shape::Round{root:3.0,minor:1.0};s[1].radii=[4.0;2];s[2].radii=[4.0;2];
        s[1].ends.reverse();s[1].radii.reverse();l[0].1.1=1;l[1].0.1=0;
        let p=assemble_links(&s,&l);
        assert_eq!(p.len(),1);assert_eq!(p[0].diameter_range,[6.0,8.0]);assert_eq!(p[0].order[1],(1,1));
        let mut duplicate=l.clone();duplicate.push(l[0]);
        assert!(assemble_links(&s,&duplicate).is_empty());
    }
    #[test]
    fn assembly_uses_real_full_rim_ids_not_coincident_geometry(){
        use cad_ir::topology::{BRepFace,BRepEdge,BRepWire,BRepShell,BRepSolid,SurfaceGeometry,
            Direction3,Point3,ParameterRange,Orientation,WireRole};
        let (stages,_)=fixture();
        // Topology-only fixture, independent of OCCT material evidence. All
        // carrier and circular-edge geometry is expressed in definition units.
        let edge=|id:u64,z:f64,r:f64|BRepEdge{id:TopologyId(id),vertices:Vec::new(),
            curve:CurveGeometry::Circle{center:Point3([0.0,0.0,z]),axis:Direction3([0.0,0.0,1.0]),radius:r, ref_dir: None},
            range:ParameterRange{start:0.0,end:std::f64::consts::TAU},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:true};
        let ids=[1u64,2,3,20,21];
        let boundaries=[vec![30,10],vec![10,11],vec![11,31],vec![30],vec![31]];
        let wires=ids.iter().zip(&boundaries).map(|(&id,edges)|BRepWire{
            id:TopologyId(id+100),edges:edges.iter().copied().map(TopologyId).collect(),edge_uses:Vec::new(),is_closed:true}).collect();
        let faces=ids.iter().map(|&id|BRepFace{id:TopologyId(id),wires:vec![TopologyId(id+100)],
            wire_roles:vec![WireRole::Outer],edge_curves:Vec::new(),uv_bounds:None,u_periodic:id<4,v_periodic:false,
            surface:match id{
                1|3=>SurfaceGeometry::Cylinder{origin:Point3([0.0;3]),axis:Direction3([0.0,0.0,1.0]),radius:if id==1{4.0}else{2.0}},
                2=>SurfaceGeometry::Cone{origin:Point3([0.0,0.0,9.0]),axis:Direction3([0.0,0.0,-1.0]),semi_angle:std::f64::consts::FRAC_PI_4},
                _=>SurfaceGeometry::Plane{origin:Point3([0.0,0.0,if id==20{0.0}else{10.0}]),normal:Direction3([0.0,0.0,1.0])},
            },orientation:Orientation::Forward,tolerance:1.0e-7,material_index:None}).collect();
        let mut brep=BRepTopology{vertices:Vec::new(),edges:vec![edge(30,0.0,4.0),edge(10,5.0,4.0),edge(11,7.0,2.0),edge(31,10.0,2.0)],
            faces,wires,loops:Vec::new(),coedges:Vec::new(),
            shells:vec![BRepShell{id:TopologyId(70),faces:ids.into_iter().map(TopologyId).collect(),is_closed:true}],
            solids:vec![BRepSolid{id:TopologyId(71),shells:vec![TopologyId(70)]}],regions:Vec::new(),bodies:Vec::new(),compounds:Vec::new()};
        let check=|b:&BRepTopology|assemble(b,&BrepAag::index(b).unwrap(),&stages,&[]);
        assert_eq!(check(&brep).len(),1);
        brep.edges[1].curve=CurveGeometry::Circle{center:Point3([0.0,0.0,5.0]),axis:Direction3([0.0,0.0,1.0]),radius:3.0, ref_dir: None};
        assert!(check(&brep).is_empty());
        brep.edges[1]=edge(10,5.0,4.0);
        brep.edges.push(edge(99,5.0,4.0));
        brep.wires[1].edges[0]=TopologyId(99);
        assert!(check(&brep).is_empty());
    }
    #[test]
    fn inner_and_outer_stages_never_merge(){
        let (mut s,l)=fixture();
        s[1].side=Side::Internal;assert!(assemble_links(&s,&l).is_empty());
        for v in &mut s{v.side=Side::Internal;v.radii=[2.0;2];}
        s[1].shape=Shape::Round{root:3.0,minor:1.0};
        s[0].terminal[0]=Terminal::Open;s[2].terminal[1]=Terminal::FlatBottom;
        let p=assemble_links(&s,&l);assert_eq!(p.len(),1);assert_eq!(p[0].diameter_range,[4.0,6.0]);
    }
}
