//! Native feature-instance inventory. Evidence remains immutable.
//! Identity is definition-local and role-sensitive, not a recognizer ordinal.
//! A relation is not proof of machining order or intent.
use std::collections::{BTreeMap,BTreeSet};
use cad_ir::topology::TopologyId;
use crate::brep_aag::{BrepAag,DihedralSource,SurfaceKind};
use crate::feature_recognition::SupportingEvidenceRecord;
use crate::aag_rules::RecessFloorCandidate;

#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum Family{
    BoreWall,ShaftWall,ConicalBlind,Countersink,CompoundBlind,Counterbore,SteppedBore,
    ExternalTaper,SteppedShaft,RectangularRing,VRecess,RoundRecess,InternalRoundRecess,ParallelWallRecess,
}
impl Family{
    fn parse(s:&str)->Option<Self>{
        Some(match s{
            "native_bore_wall"=>Self::BoreWall,"native_shaft_wall"=>Self::ShaftWall,
            "native_conical_blind"=>Self::ConicalBlind,"native_countersink"=>Self::Countersink,
            "native_countersunk_drill_blind"=>Self::CompoundBlind,"native_counterbore"=>Self::Counterbore,
            "native_stepped_bore"=>Self::SteppedBore,"native_external_taper"=>Self::ExternalTaper,
            "native_stepped_shaft"=>Self::SteppedShaft,"native_annular_recess"=>Self::RectangularRing,
            "native_v_annular_recess"=>Self::VRecess,"native_round_annular_recess"=>Self::RoundRecess,
            "native_internal_round_recess"=>Self::InternalRoundRecess,_=>return None
        })
    }
    pub fn label(self)->&'static str{
        match self{
            Self::BoreWall=>"孔壁",Self::ShaftWall=>"轴壁",Self::ConicalBlind=>"锥底盲孔",
            Self::Countersink=>"锥形扩口",Self::CompoundBlind=>"双锥面复合孔",Self::Counterbore=>"沉孔",
            Self::SteppedBore=>"阶梯孔",Self::ExternalTaper=>"外圆锥过渡",Self::SteppedShaft=>"阶梯轴",
            Self::RectangularRing=>"矩形环槽",Self::VRecess=>"V 形环槽",Self::RoundRecess=>"外圆底环槽",
            Self::InternalRoundRecess=>"内圆底环槽",Self::ParallelWallRecess=>"平行双壁凹区候选",
        }
    }
}
#[derive(Clone,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub struct InstanceKey{
    pub family:Family,
    pub solid:TopologyId,
    pub defining:Vec<TopologyId>,
    pub constituent:Vec<TopologyId>,
    pub hosts:Vec<TopologyId>,
    pub bottom:Vec<TopologyId>,
}
#[derive(Clone,Debug)]
pub struct Instance{
    pub key:InstanceKey,
    pub parameters:serde_json::Value,
    /// Original native producer-local evidence ordinals, not legacy UI offsets.
    pub evidence:Vec<usize>,
    pub inconsistent_duplicate:bool,
}
impl Instance{
    fn owned(&self)->BTreeSet<TopologyId>{
        self.key.defining.iter().chain(&self.key.constituent).copied().collect()
    }
}
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum RelationKind{Contains,UnresolvedOverlap,SharedSupport}
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct Relation{
    /// Indices into the deterministically ordered instances. Contains points
    /// from parent to child. Other relations are unordered.
    pub a:usize,pub b:usize,pub kind:RelationKind,pub shared:Vec<TopologyId>,
}
#[derive(Clone,Debug,Default)]
pub struct Inventory{
    pub instances:Vec<Instance>,
    pub relations:Vec<Relation>,
    pub rejected:usize,
    pub duplicates:usize,
    pub relations_complete:bool,
}
fn sorted_unique(ids:&[TopologyId])->Vec<TopologyId>{
    let mut v=ids.to_vec();v.sort_unstable();v.dedup();v
}
fn indices_match(g:&BrepAag,ids:&[TopologyId],indices:&[usize])->bool{
    ids.len()==indices.len()&&ids.iter().zip(indices).all(|(&id,&i)|g.face_index(id)==Some(i))
}
fn key(g:&BrepAag,family:Family,def:&[TopologyId],parts:&[TopologyId],hosts:&[TopologyId],bottom:&[TopologyId])->Option<InstanceKey>{
    let defining=sorted_unique(def);let constituent=sorted_unique(parts);let hosts=sorted_unique(hosts);let bottom=sorted_unique(bottom);
    if defining.is_empty()||defining.len()!=def.len()||constituent.len()!=parts.len()||
        defining.iter().any(|id|constituent.contains(id)||hosts.contains(id))||
        constituent.iter().any(|id|hosts.contains(id))||
        bottom.iter().any(|id|!defining.contains(id)&&!constituent.contains(id)){return None;}
    let anchor=g.nodes().get(&defining[0])?;
    if !anchor.closed_solid||anchor.solids.len()!=1||anchor.shells.len()!=1{return None;}
    let solid=anchor.solids[0];
    let all:BTreeSet<_>=defining.iter().chain(&constituent).chain(&hosts).copied().collect();
    for id in &all{
        let n=g.nodes().get(id)?;
        if !n.closed_solid||n.solids!=anchor.solids||n.shells!=anchor.shells||
            n.analytic.is_none()||!n.tolerance.is_finite()||n.tolerance<0.0||g.has_ambiguous_boundary(*id){return None;}
    }
    if g.subgraph_components(&all).len()!=1{return None;}
    Some(InstanceKey{family,solid,defining,constituent,hosts,bottom})
}
fn from_record(g:&BrepAag,r:&SupportingEvidenceRecord)->Option<Instance>{
    let family=Family::parse(&r.family)?;
    if !indices_match(g,&r.defining_faces,&r.defining_face_indices)||
        !indices_match(g,&r.constituent_faces,&r.constituent_face_indices)||
        !indices_match(g,&r.host_faces,&r.host_face_indices)||
        !r.instance_face_groups.is_empty()||!r.instance_face_group_indices.is_empty(){return None;}
    // Only native producer conventions explicitly identify a bottom. A flat
    // cap classification without its mapped source ID cannot fill this role.
    let bottom=match family{
        Family::ConicalBlind if r.defining_faces.len()==2=>vec![r.defining_faces[1]],
        Family::CompoundBlind if r.defining_faces.len()==3=>vec![r.defining_faces[2]],
        _=>Vec::new(),
    };
    if bottom.iter().any(|id|g.nodes().get(id).map(|n|n.surface)!=Some(SurfaceKind::Cone)){return None;}
    let key=key(g,family,&r.defining_faces,&r.constituent_faces,&r.host_faces,&bottom)?;
    Some(Instance{key,parameters:r.record.clone(),evidence:vec![r.evidence_index],inconsistent_duplicate:false})
}
fn from_recess(g:&BrepAag,r:&RecessFloorCandidate,scale:f64)->Option<Instance>{
    if g.source()!=DihedralSource::Occt{return None;}
    let width=r.width*scale;let length=r.common_length*scale;
    if !width.is_finite()||width<=0.0||!length.is_finite()||length<=0.0{return None;}
    // Both walls are part of this local hypothesis, not external hosts.
    let key=key(g,Family::ParallelWallRecess,&[r.floor],&r.walls,&[],&[r.floor])?;
    Some(Instance{key,parameters:serde_json::json!({"width_mm":width,"common_length_mm":length,
        "rim_ids":r.rims.map(|id|id.0),"scope":"local recess hypothesis; floor role provisional"}),
        evidence:Vec::new(),inconsistent_duplicate:false})
}
fn insert(map:&mut BTreeMap<InstanceKey,Instance>,v:Instance,duplicates:&mut usize){
    if let Some(old)=map.get_mut(&v.key){
        *duplicates+=1;
        // Never silently select competing parameter values. Retain the
        // evidence ordinals and mark the instance unusable for automation.
        old.inconsistent_duplicate|=old.parameters!=v.parameters;
        old.evidence.extend(v.evidence);old.evidence.sort_unstable();old.evidence.dedup();
    }else{map.insert(v.key.clone(),v);}
}
fn contains(parent:&Instance,child:&Instance,p:&BTreeSet<TopologyId>,c:&BTreeSet<TopologyId>)->bool{
    use Family::*;
    if parent.inconsistent_duplicate||child.inconsistent_duplicate||p.len()<=c.len()||
        !c.is_subset(p)||!child.key.hosts.iter().all(|id|p.contains(id)||parent.key.hosts.contains(id)){return false;}
    matches!((parent.key.family,child.key.family),
        (ConicalBlind|Countersink|CompoundBlind|Counterbore|SteppedBore,BoreWall)|
        (CompoundBlind,ConicalBlind|Countersink)|
        (SteppedShaft,ShaftWall|RectangularRing)|
        (VRecess,ExternalTaper))
}
pub fn build(g:&BrepAag,records:&[SupportingEvidenceRecord],recesses:&[RecessFloorCandidate],scale:f64,
    pair_limit:usize)->Inventory{
    let mut out=Inventory{relations_complete:true,..Inventory::default()};
    let mut map=BTreeMap::new();
    for r in records{
        match from_record(g,r){Some(v)=>insert(&mut map,v,&mut out.duplicates),None=>out.rejected+=1}
    }
    for r in recesses{
        match from_recess(g,r,scale){Some(v)=>insert(&mut map,v,&mut out.duplicates),None=>out.rejected+=1}
    }
    out.instances=map.into_values().collect();
    // Inverted index avoids comparing disjoint features. Host/host overlaps
    // are informational; owned/owned overlaps require an explicit relation.
    let owned:Vec<_>=out.instances.iter().map(Instance::owned).collect();
    let mut face_index=BTreeMap::<TopologyId,Vec<usize>>::new();
    for (i,v) in out.instances.iter().enumerate(){
        let faces:BTreeSet<_>=owned[i].iter().chain(&v.key.hosts).copied().collect();
        for f in faces{face_index.entry(f).or_default().push(i);}
    }
    let mut pairs=BTreeSet::new();
    let mut work=0usize;
    for ids in face_index.values(){
        for (pos,&a) in ids.iter().enumerate(){
            for &b in &ids[pos+1..]{
                if work==pair_limit{
                    out.relations_complete=false;
                    return out; // No partial conflict inventory.
                }
                work+=1;pairs.insert((a,b));
            }
        }
    }
    for (a,b) in pairs{
        let x=&out.instances[a];let y=&out.instances[b];
        let shared:Vec<_>=owned[a].intersection(&owned[b]).copied().collect();
        if !shared.is_empty(){
            let (a,b,kind)=if contains(x,y,&owned[a],&owned[b]){(a,b,RelationKind::Contains)}
                else if contains(y,x,&owned[b],&owned[a]){(b,a,RelationKind::Contains)}
                else{(a,b,RelationKind::UnresolvedOverlap)};
            out.relations.push(Relation{a,b,kind,shared});
        }else{
            let xs:BTreeSet<_>=owned[a].iter().chain(&x.key.hosts).copied().collect();
            let ys:BTreeSet<_>=owned[b].iter().chain(&y.key.hosts).copied().collect();
            let shared=xs.intersection(&ys).copied().collect();
            out.relations.push(Relation{a,b,kind:RelationKind::SharedSupport,shared});
        }
    }
    out
}

#[cfg(test)]
mod tests{
    use super::*;
    fn instance(family:Family,def:&[u64],parts:&[u64],hosts:&[u64])->Instance{
        let ids=|v:&[u64]|v.iter().copied().map(TopologyId).collect();
        Instance{key:InstanceKey{family,solid:TopologyId(100),defining:ids(def),constituent:ids(parts),
            hosts:ids(hosts),bottom:Vec::new()},parameters:serde_json::json!({"diameter_mm":4.0}),
            evidence:vec![0],inconsistent_duplicate:false}
    }
    #[test]
    fn known_parent_contains_component_but_not_unrelated_overlap(){
        let p=instance(Family::SteppedShaft,&[1,2,3],&[4,5],&[]);
        let c=instance(Family::RectangularRing,&[2],&[4,5],&[1,3]);
        assert!(contains(&p,&c,&p.owned(),&c.owned()));
        let other=instance(Family::SteppedBore,&[2],&[],&[]);
        assert!(!contains(&p,&other,&p.owned(),&other.owned()));
        let wrong=instance(Family::RectangularRing,&[2],&[4,5],&[1,9]);
        assert!(!contains(&p,&wrong,&p.owned(),&wrong.owned()));
    }
    #[test]
    fn same_roles_deduplicate_but_conflicting_parameters_stay_flagged(){
        let mut map=BTreeMap::new();let mut count=0;
        let a=instance(Family::BoreWall,&[1],&[],&[]);
        let mut b=a.clone();b.evidence=vec![1];
        insert(&mut map,a.clone(),&mut count);insert(&mut map,b,&mut count);
        assert_eq!(map.len(),1);assert_eq!(map[&a.key].evidence,vec![0,1]);
        assert!(!map[&a.key].inconsistent_duplicate);
        let mut c=a.clone();c.parameters=serde_json::json!({"diameter_mm":5.0});
        insert(&mut map,c,&mut count);
        assert_eq!(count,2);assert!(map[&a.key].inconsistent_duplicate);
    }
}
