//! Native feature-instance inventory. Evidence remains immutable.
//! Identity is definition-local and role-sensitive, not a recognizer ordinal.
//! A relation is not proof of machining order or intent.
use std::collections::{BTreeMap,BTreeSet};
use cad_ir::topology::TopologyId;
use crate::topology::brep_aag::{BrepAag,DihedralSource,SurfaceKind,EdgeTopology};
use crate::topology::EdgeAdjacencyKind;
use crate::machining::evidence::SupportingEvidenceRecord;
use crate::machining::recess_seed::RecessFloorCandidate;

#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum Family{
    BoreWall,ShaftWall,ConicalBlind,Countersink,CompoundBlind,Counterbore,SteppedBore,
    ExternalTaper,SteppedShaft,RectangularRing,VRecess,RoundRecess,InternalRoundRecess,ParallelWallRecess,MixedExternalProfile,MixedInternalProfile,OpenStraightSlot,BlindEndSlot,RectangularPocket,RoundedPocketCandidate,RoundedBlindEndSlotCandidate,ConvexPolygonPocket,RoundedThroughSlotCandidate,AxialKeyseatCandidate,FoldedRectangularPocketCandidate,NonconvexPolygonPocket,PolygonBossCandidate,OpenStepCandidate,StraightRibCandidate,IslandPocketCandidate,MultilevelStepCandidate,PartialBoreWallCandidate,PerforatedPocketCandidate,NestedPocketCandidate,MixedPocketCandidate,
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
            "native_internal_round_recess"=>Self::InternalRoundRecess,
            "native_mixed_external_profile"=>Self::MixedExternalProfile,"native_mixed_internal_profile"=>Self::MixedInternalProfile,
            "native_open_straight_slot"=>Self::OpenStraightSlot,"native_blind_end_slot"=>Self::BlindEndSlot,"native_rectangular_pocket"=>Self::RectangularPocket,"native_rounded_pocket_candidate"=>Self::RoundedPocketCandidate,"native_rounded_blind_end_slot_candidate"=>Self::RoundedBlindEndSlotCandidate,"native_convex_polygon_pocket"=>Self::ConvexPolygonPocket,"native_rounded_through_slot_candidate"=>Self::RoundedThroughSlotCandidate,"native_axial_keyseat_candidate"=>Self::AxialKeyseatCandidate,"native_folded_rectangular_pocket_candidate"=>Self::FoldedRectangularPocketCandidate,"native_nonconvex_polygon_pocket"=>Self::NonconvexPolygonPocket,"native_polygon_boss_candidate"=>Self::PolygonBossCandidate,"native_open_step_candidate"=>Self::OpenStepCandidate,"native_straight_rib_candidate"=>Self::StraightRibCandidate,"native_island_pocket_candidate"=>Self::IslandPocketCandidate,"native_multilevel_step_candidate"=>Self::MultilevelStepCandidate,"native_partial_bore_wall_candidate"=>Self::PartialBoreWallCandidate,"native_perforated_pocket_candidate"=>Self::PerforatedPocketCandidate,"native_nested_pocket_candidate"=>Self::NestedPocketCandidate,"native_mixed_pocket_candidate"=>Self::MixedPocketCandidate,_=>return None
        })
    }
    pub fn stable_name(self)->&'static str{
        match self{
            Self::BoreWall=>"native_bore_wall",
            Self::ShaftWall=>"native_shaft_wall",
            Self::ConicalBlind=>"native_conical_blind",
            Self::Countersink=>"native_countersink",
            Self::CompoundBlind=>"native_countersunk_drill_blind",
            Self::Counterbore=>"native_counterbore",
            Self::SteppedBore=>"native_stepped_bore",
            Self::ExternalTaper=>"native_external_taper",
            Self::SteppedShaft=>"native_stepped_shaft",
            Self::RectangularRing=>"native_annular_recess",
            Self::VRecess=>"native_v_annular_recess",
            Self::RoundRecess=>"native_round_annular_recess",
            Self::InternalRoundRecess=>"native_internal_round_recess",
            Self::MixedExternalProfile=>"native_mixed_external_profile",
            Self::MixedInternalProfile=>"native_mixed_internal_profile",
            Self::OpenStraightSlot=>"native_open_straight_slot",
            Self::BlindEndSlot=>"native_blind_end_slot",
            Self::RectangularPocket=>"native_rectangular_pocket",
            Self::RoundedPocketCandidate=>"native_rounded_pocket_candidate",
            Self::RoundedBlindEndSlotCandidate=>"native_rounded_blind_end_slot_candidate",
            Self::ConvexPolygonPocket=>"native_convex_polygon_pocket",
            Self::RoundedThroughSlotCandidate=>"native_rounded_through_slot_candidate",
            Self::AxialKeyseatCandidate=>"native_axial_keyseat_candidate",
            Self::FoldedRectangularPocketCandidate=>"native_folded_rectangular_pocket_candidate",
            Self::NonconvexPolygonPocket=>"native_nonconvex_polygon_pocket",
            Self::PolygonBossCandidate=>"native_polygon_boss_candidate",
            Self::OpenStepCandidate=>"native_open_step_candidate",
            Self::StraightRibCandidate=>"native_straight_rib_candidate",
            Self::IslandPocketCandidate=>"native_island_pocket_candidate",
            Self::MultilevelStepCandidate=>"native_multilevel_step_candidate",
            Self::PartialBoreWallCandidate=>"native_partial_bore_wall_candidate",
            Self::PerforatedPocketCandidate=>"native_perforated_pocket_candidate",
            Self::NestedPocketCandidate=>"native_nested_pocket_candidate",
            Self::MixedPocketCandidate=>"native_mixed_pocket_candidate",
            Self::ParallelWallRecess=>"native_parallel_wall_recess",
        }
    }
    pub fn label(self)->&'static str{
        match self{
            Self::BoreWall=>"孔壁",Self::ShaftWall=>"轴壁",Self::ConicalBlind=>"锥底盲孔",
            Self::Countersink=>"锥形扩口",Self::CompoundBlind=>"双锥面复合孔",Self::Counterbore=>"沉孔",
            Self::SteppedBore=>"阶梯孔",Self::ExternalTaper=>"外圆锥过渡",Self::SteppedShaft=>"阶梯轴",
            Self::RectangularRing=>"矩形环槽",Self::VRecess=>"V 形环槽",Self::RoundRecess=>"外圆底环槽",
            Self::InternalRoundRecess=>"内圆底环槽",Self::ParallelWallRecess=>"平行双壁凹区候选",
            Self::MixedExternalProfile=>"混合外回转轮廓",Self::MixedInternalProfile=>"混合内回转轮廓",
            Self::OpenStraightSlot=>"两端开放直槽",Self::BlindEndSlot=>"单端开放直槽",Self::RectangularPocket=>"封闭矩形型腔",Self::RoundedPocketCandidate=>"双圆端型腔候选",Self::RoundedBlindEndSlotCandidate=>"单圆端开放槽候选",Self::ConvexPolygonPocket=>"封闭凸多边形型腔",Self::RoundedThroughSlotCandidate=>"圆端无底贯通槽候选",Self::AxialKeyseatCandidate=>"轴向键槽几何候选",Self::FoldedRectangularPocketCandidate=>"折叠封闭矩形型腔候选",Self::NonconvexPolygonPocket=>"封闭非凸多边形型腔",Self::PolygonBossCandidate=>"多边形凸台候选",Self::OpenStepCandidate=>"开放式台阶候选",Self::StraightRibCandidate=>"直线筋板候选",Self::IslandPocketCandidate=>"带岛型腔候选",Self::MultilevelStepCandidate=>"多级台阶候选",Self::PartialBoreWallCandidate=>"局部内圆柱壁候选",Self::PerforatedPocketCandidate=>"带孔底型腔候选",Self::NestedPocketCandidate=>"多层嵌套型腔候选",Self::MixedPocketCandidate=>"混合内环型腔候选",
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
// Separate from overlap/containment: adjacency is not evidence of
// overlapping removed volumes or a manufacturing sequence.
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct InstanceContact{
    pub a:usize,pub b:usize,
    pub edges:Vec<ContactEdge>,
}
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct ContactEdge{
    pub edge:TopologyId,pub faces:[TopologyId;2],pub kind:EdgeAdjacencyKind,
}
#[derive(Clone,Debug,Default)]
pub struct Inventory{
    pub instances:Vec<Instance>,
    pub relations:Vec<Relation>,
    pub rejected:usize,
    pub duplicates:usize,
    pub relations_complete:bool,
    pub producers_complete:bool,
    pub contacts:Vec<InstanceContact>,
    pub contacts_complete:bool,
    pub bore_links:Vec<super::bore_links::BoreLink>,
    pub bore_links_complete:bool,
    pub bore_groups:Vec<super::bore_links::BoreGroup>,
    pub bore_groups_complete:bool,
    pub bore_recess_contacts:Vec<super::bore_links::BoreRecessContact>,
    pub bore_recess_contacts_complete:bool,
    pub resolution:Option<Resolution>,
}
#[derive(Clone,Copy,Debug,PartialEq,Eq,PartialOrd,Ord)]
pub enum EvidenceGrade{Conflict,SearchIncomplete,Partial,GeometricCandidate}
impl EvidenceGrade{
    pub fn label(self)->&'static str{match self{
        Self::Conflict=>"证据冲突",Self::SearchIncomplete=>"搜索未完整",
        Self::Partial=>"局部证据",Self::GeometricCandidate=>"几何候选",
    }}
}
pub fn evidence_grades(inv:&Inventory)->Vec<EvidenceGrade>{
    let complete=inv.producers_complete&&inv.relations_complete&&inv.contacts_complete&&inv.bore_links_complete&&
        inv.bore_groups_complete&&inv.bore_recess_contacts_complete;
    let mut grades:Vec<_>=inv.instances.iter().map(|v|{
        if v.inconsistent_duplicate{EvidenceGrade::Conflict}
        else if !complete||inv.resolution.as_ref().is_none_or(|r|!r.complete||r.dispositions.len()!=inv.instances.len()){EvidenceGrade::SearchIncomplete}
        else if matches!(v.key.family,Family::PartialBoreWallCandidate|Family::ParallelWallRecess)||
            v.key.family==Family::BoreWall&&v.parameters.get("bore_kind").and_then(|v|v.as_str()).is_none_or(|s|s=="unresolved"){
            EvidenceGrade::Partial
        }else{EvidenceGrade::GeometricCandidate}
    }).collect();
    if let Some(res)=&inv.resolution{
        for (i,d) in res.dispositions.iter().enumerate(){
            if let Some(g)=grades.get_mut(i){
                if *d==Disposition::UnresolvedConflict{*g=EvidenceGrade::Conflict;}
                else if (!res.complete||*d==Disposition::SearchIncomplete)&&*g!=EvidenceGrade::Conflict{*g=EvidenceGrade::SearchIncomplete;}
            }
        }
    }
    for r in inv.relations.iter().filter(|r|r.kind==RelationKind::UnresolvedOverlap){
        for i in [r.a,r.b]{if let Some(g)=grades.get_mut(i){*g=EvidenceGrade::Conflict;}}
    }
    grades
}
// This view never deletes hypotheses. Verified containment keeps a
// component subordinate even if its containing candidate is blocked.
// Conflicts propagate to containing parents, not to unrelated siblings.
#[derive(Clone,Copy,Debug,PartialEq,Eq)]
pub enum Disposition{PrimaryCandidate,ContainedComponent,UnresolvedConflict,SearchIncomplete}
impl Disposition{
    pub fn label(self)->&'static str{match self{
        Self::PrimaryCandidate=>"独立候选",Self::ContainedComponent=>"组成证据",
        Self::UnresolvedConflict=>"冲突保留",Self::SearchIncomplete=>"搜索未完整",
    }}
}
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct ConflictGroup{
    pub members:Vec<usize>,pub shared_faces:Vec<TopologyId>,pub duplicate_parameters:bool,
}
#[derive(Clone,Debug,PartialEq,Eq)]
pub struct Resolution{
    pub dispositions:Vec<Disposition>,pub parents:Vec<Vec<usize>>,
    pub conflicts:Vec<ConflictGroup>,pub complete:bool,
}
pub fn resolve(inv:&Inventory,limit:usize)->Resolution{
    use Disposition::*;
    let n=inv.instances.len();
    let incomplete=||Resolution{dispositions:vec![SearchIncomplete;n],parents:vec![Vec::new();n],
        conflicts:Vec::new(),complete:false};
    if !inv.relations_complete{return incomplete();}
    let mut work=0usize;
    let mut parents=vec![Vec::new();n];
    let mut conflicts=vec![BTreeSet::new();n];
    let mut shared=BTreeMap::<(usize,usize),BTreeSet<TopologyId>>::new();
    let owned:Vec<_>=inv.instances.iter().map(Instance::owned).collect();
    let mut blocked:BTreeSet<_>=inv.instances.iter().enumerate()
        .filter_map(|(i,v)|v.inconsistent_duplicate.then_some(i)).collect();
    let mut seen=BTreeSet::new();
    for r in &inv.relations{
        if work>=limit{return incomplete();}work+=1;
        if r.a>=n||r.b>=n||r.a==r.b||!seen.insert((r.a.min(r.b),r.a.max(r.b)))||
            inv.instances[r.a].key.solid!=inv.instances[r.b].key.solid{return incomplete();}
        match r.kind{
            RelationKind::Contains=>{
                if !contains(&inv.instances[r.a],&inv.instances[r.b],&owned[r.a],&owned[r.b]){
                    return incomplete();
                }
                parents[r.b].push(r.a);
            }
            RelationKind::UnresolvedOverlap=>{
                let actual:BTreeSet<_>=owned[r.a].intersection(&owned[r.b]).copied().collect();
                if actual.is_empty()||actual!=r.shared.iter().copied().collect(){return incomplete();}
                conflicts[r.a].insert(r.b);conflicts[r.b].insert(r.a);
                blocked.insert(r.a);blocked.insert(r.b);
                shared.insert((r.a.min(r.b),r.a.max(r.b)),actual);
            }
            RelationKind::SharedSupport=>{
                if !owned[r.a].is_disjoint(&owned[r.b]){return incomplete();}
            }
        }
    }
    // Strict containment (including the special equal-sized seed
    // refinement) is acyclic. Validate the complete graph nonetheless.
    let mut remaining:Vec<_>=parents.iter().map(Vec::len).collect();
    let mut children=vec![Vec::new();n];
    for (c,ps) in parents.iter_mut().enumerate(){
        ps.sort_unstable();
        for &p in ps.iter(){children[p].push(c);}
    }
    let mut ready:BTreeSet<_>=(0..n).filter(|&i|remaining[i]==0).collect();
    let mut count=0;
    while let Some(i)=ready.pop_first(){
        count+=1;
        for &c in &children[i]{
            if work>=limit{return incomplete();}work+=1;
            remaining[c]-=1;if remaining[c]==0{ready.insert(c);}
        }
    }
    if count!=n{return incomplete();}
    // Two incomparable parents of a component are not silently ranked.
    // If one parent transitively contains the other, retain the hierarchy.
    for (child,ps) in parents.iter().enumerate(){
        for (pos,&a) in ps.iter().enumerate(){
            for &b in &ps[pos+1..]{
                let (mut reachable,mut stack)=(BTreeSet::new(),vec![a]);
                let mut found=false;
                while let Some(i)=stack.pop(){
                    if work>=limit{return incomplete();}work+=1;
                    if i==b{found=true;break;}
                    if reachable.insert(i){stack.extend(parents[i].iter().copied());}
                }
                if !found{
                    reachable.clear();stack.push(b);
                    while let Some(i)=stack.pop(){
                        if work>=limit{return incomplete();}work+=1;
                        if i==a{found=true;break;}
                        if reachable.insert(i){stack.extend(parents[i].iter().copied());}
                    }
                }
                if !found{
                    // The shared component is itself ambiguous; it must not
                    // reappear as an independent primary when both parents fail.
                    blocked.insert(child);blocked.insert(a);blocked.insert(b);
                    conflicts[a].insert(b);conflicts[b].insert(a);
                    conflicts[child].insert(a);conflicts[a].insert(child);
                    conflicts[child].insert(b);conflicts[b].insert(child);
                }
            }
        }
    }
    // Every containing ancestor of a blocked component is also unsafe as
    // a primary candidate. Retain an explicit dependency in the group.
    let mut stack:Vec<_>=blocked.iter().copied().collect();
    while let Some(i)=stack.pop(){
        for &p in &parents[i]{
            if work>=limit{return incomplete();}work+=1;
            conflicts[i].insert(p);conflicts[p].insert(i);
            if blocked.insert(p){stack.push(p);}
        }
    }
    let mut groups=Vec::new();let mut visited=BTreeSet::new();
    for &start in &blocked{
        if visited.contains(&start){continue;}
        let mut stack=vec![start];let mut members=BTreeSet::new();let mut faces=BTreeSet::new();
        while let Some(i)=stack.pop(){
            if !visited.insert(i){continue;}
            members.insert(i);
            for &j in &conflicts[i]{
                if work>=limit{return incomplete();}work+=1;
                if let Some(es)=shared.get(&(i.min(j),i.max(j))){faces.extend(es.iter().copied());}
                stack.push(j);
            }
        }
        groups.push(ConflictGroup{duplicate_parameters:members.iter().any(|&i|inv.instances[i].inconsistent_duplicate),
            members:members.into_iter().collect(),shared_faces:faces.into_iter().collect()});
    }
    let dispositions=(0..n).map(|i|{
        if blocked.contains(&i){UnresolvedConflict}
        else if !parents[i].is_empty(){ContainedComponent}
        else{PrimaryCandidate}
    }).collect();
    Resolution{dispositions,parents,conflicts:groups,complete:true}
}

// Definition-local IDs and source indices are not dataset STEP traversal indices.
pub fn evaluation_export(g:&BrepAag,inv:&Inventory,geometry_id:Option<u64>)->serde_json::Value{
    let grades=evidence_grades(inv);
    let faces=g.nodes().keys().map(|id|serde_json::json!({"id":id.0,"source_index":g.face_index(*id)})).collect::<Vec<_>>();
    let instances=inv.instances.iter().enumerate().map(|(i,v)|{
        let disposition=inv.resolution.as_ref().filter(|r|r.complete)
            .and_then(|r|r.dispositions.get(i)).map(|d|match d{
                Disposition::PrimaryCandidate=>"primary",Disposition::ContainedComponent=>"component",
                Disposition::UnresolvedConflict=>"conflict",Disposition::SearchIncomplete=>"incomplete",
            }).unwrap_or("incomplete");
        let grade=match grades[i]{EvidenceGrade::Conflict=>"conflict",EvidenceGrade::SearchIncomplete=>"incomplete",
            EvidenceGrade::Partial=>"partial",EvidenceGrade::GeometricCandidate=>"candidate"};
        serde_json::json!({"id":i,"family":v.key.family.stable_name(),"solid_id":v.key.solid.0,
            "faces":v.owned().iter().map(|id|id.0).collect::<Vec<_>>(),
            "defining":v.key.defining.iter().map(|id|id.0).collect::<Vec<_>>(),
            "constituent":v.key.constituent.iter().map(|id|id.0).collect::<Vec<_>>(),
            "hosts":v.key.hosts.iter().map(|id|id.0).collect::<Vec<_>>(),
            "bottom":v.key.bottom.iter().map(|id|id.0).collect::<Vec<_>>(),
            "disposition":disposition,"grade":grade,"parameters":v.parameters,
            "evidence":v.evidence,"inconsistent_duplicate":v.inconsistent_duplicate})
    }).collect::<Vec<_>>();
    serde_json::json!({"schema":"drafton.feature-inventory.v1","geometry_id":geometry_id,
        "face_identity":"definition_local_topology_id","faces":faces,"instances":instances,
        "complete":inv.producers_complete&&inv.relations_complete&&inv.contacts_complete&&inv.bore_links_complete&&
            inv.bore_groups_complete&&inv.bore_recess_contacts_complete&&inv.resolution.as_ref().is_some_and(|r|r.complete),
        "rejected_records":inv.rejected,"duplicate_records":inv.duplicates})
}
fn sorted_unique(ids:&[TopologyId])->Vec<TopologyId>{
    let mut v=ids.to_vec();v.sort_unstable();v.dedup();v
}
fn indices_match(g:&BrepAag,ids:&[TopologyId],indices:&[usize])->bool{
    ids.len()==indices.len()&&ids.iter().zip(indices).all(|(&id,&i)|g.face_index(id)==Some(i))
}
fn key(g:&BrepAag,family:Family,def:&[TopologyId],parts:&[TopologyId],hosts:&[TopologyId],bottom:&[TopologyId])->Option<InstanceKey>{
    let host_count=hosts.len();
    let defining=sorted_unique(def);let constituent=sorted_unique(parts);let hosts=sorted_unique(hosts);let bottom=sorted_unique(bottom);
    if defining.is_empty()||defining.len()!=def.len()||constituent.len()!=parts.len()||hosts.len()!=host_count||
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
            n.analytic.is_none()||!n.tolerance.is_finite()||n.tolerance<0.0||g.face_edges(*id).is_empty()||
            g.face_edges(*id).iter().any(|e|!matches!(g.edges()[e].topology,EdgeTopology::Manifold|EdgeTopology::Seam)){return None;}
    }
    if g.subgraph_components(&all).len()!=1{return None;}
    Some(InstanceKey{family,solid,defining,constituent,hosts,bottom})
}
fn from_record(g:&BrepAag,r:&SupportingEvidenceRecord)->Option<Instance>{
    let family=Family::parse(&r.family)?;
    // Typed producer contract: reject malformed records rather than treating
    // arbitrary face sets as valid instances. Dimensions remain evidence.
    let d=&r.defining_faces;let p=&r.constituent_faces;let h=&r.host_faces;
    if d.is_empty()||d.iter().chain(p).chain(h).any(|id|!g.nodes().contains_key(id)){return None;}
    let types=|ids:&[TopologyId],kind:SurfaceKind|ids.iter().all(|id|g.nodes().get(id).is_some_and(|n|n.surface==kind));
    // Explicit planar bottom IDs belong to the feature, never to its hosts.
    // Recheck the terminal cylinder-to-disk incidence at the inventory boundary.
    let flat_family=matches!(family,Family::BoreWall|Family::Countersink|Family::Counterbore|Family::SteppedBore|Family::MixedInternalProfile);
    let flat_bottom=match r.record.get("bottom_face_id"){
        None=>None,
        Some(v) if v.is_null()=>None,
        Some(v)=>{
            if !flat_family{return None;}
            let id=TopologyId(v.as_u64()?);
            let terminal=if matches!(family,Family::BoreWall|Family::Countersink){*d.first()?}else{*d.last()?};
            if !p.contains(&id)||!types(&[id],SurfaceKind::Plane)||!types(&[terminal],SurfaceKind::Cylinder){return None;}
            let rims=g.shared_edges(terminal,id);
            if rims.len()!=1||g.face_edges(id)!=rims||
                !g.edges().get(&rims[0]).is_some_and(|e|e.topology==EdgeTopology::Manifold&&e.closed&&e.analytic_valid&&e.curve==crate::topology::brep_aag::CurveKind::Circle)||
                (g.source()==DihedralSource::Occt&&g.dihedrals().get(&rims[0])!=Some(&EdgeAdjacencyKind::Concave)){return None;}
            Some(id)
        }
    };
    let kind=r.record.get("bore_kind").and_then(|v|v.as_str());
    let expected_flat=match family{
        Family::BoreWall=>kind==Some("flat_blind"),
        Family::Countersink=>r.record.get("opposite_end").and_then(|v|v.as_str())==Some("flat_cap"),
        Family::Counterbore|Family::SteppedBore=>kind==Some("stepped_blind"),
        Family::MixedInternalProfile=>r.record.get("end_conditions").and_then(|v|v.as_array())
            .and_then(|v|v.get(1)).and_then(|v|v.as_str())==Some("flat_bottom"),
        _=>false,
    };
    // Bore wall may be a partial component with a verified cap but no open
    // entry of its own (e.g. the deepest stage of a counterbore).
    if (expected_flat&&flat_bottom.is_none())||
        (flat_bottom.is_some()&&!expected_flat&&!(family==Family::BoreWall&&kind==Some("unresolved"))){return None;}
    let flat_count=usize::from(flat_bottom.is_some());
    let valid=match family{
        Family::MixedPocketCandidate=>{
            use EdgeAdjacencyKind::{Concave,Convex};
            if g.source()!=DihedralSource::Occt||d.len()!=1||h.is_empty()||h.len()>9||p.len()>640||
                !types(d,SurfaceKind::Plane)||!types(p,SurfaceKind::Plane){return None;}
            let host=TopologyId(r.record.get("mouth_host_id")?.as_u64()?);
            if !h.contains(&host)||!types(&[host],SurfaceKind::Plane){return None;}
            let ids=|v:&serde_json::Value|->Option<Vec<TopologyId>>{v.as_array()?.iter().map(|x|x.as_u64().map(TopologyId)).collect()};
            let outer=ids(r.record.get("outer_wall_ids")?)?;
            let rim=ids(r.record.get("floor_outer_rim_ids")?)?;
            let mouth=ids(r.record.get("mouth_edge_ids")?)?;
            let branches=r.record.get("branches")?.as_array()?;
            let openings=r.record.get("openings")?.as_array()?;
            let depth=r.record.get("depth_mm")?.as_f64()?;
            let positive=|v:&serde_json::Value,n:&str|v.get(n).and_then(|x|x.as_f64()).is_some_and(|x|x.is_finite()&&x>0.);
            if !(3..=64).contains(&outer.len())||rim.len()!=outer.len()||mouth.len()!=outer.len()||
                !(2..=8).contains(&(branches.len()+openings.len()))||openings.len()+1!=h.len()||
                !positive(&r.record,"depth_mm")||!positive(&r.record,"floor_area_mm2")||
                r.record.get("branch_count")?.as_u64()!=Some(branches.len() as u64)||
                r.record.get("opening_count")?.as_u64()!=Some(openings.len() as u64){return None;}
            let native=|edge:TopologyId,anchor:TopologyId,walls:&[TopologyId],kind|{
                let fs=g.edge_faces(edge);fs.len()==2&&fs.contains(&anchor)&&fs.iter().any(|f|walls.contains(f))&&g.dihedrals().get(&edge)==Some(&kind)
            };
            let mut parts:BTreeSet<_>=outer.iter().copied().collect();
            let mut floor_edges:BTreeSet<_>=rim.iter().copied().collect();
            let mut boundary:BTreeSet<_>=mouth.iter().copied().collect();
            let mut supports=BTreeSet::from([host]);let mut kinds=BTreeSet::new();
            if parts.len()!=outer.len()||floor_edges.len()!=rim.len()||boundary.len()!=mouth.len()||
                !rim.iter().all(|&id|native(id,d[0],&outer,Concave))||
                !mouth.iter().all(|&id|native(id,host,&outer,Convex)){return None;}
            for v in branches{
                let cap=TopologyId(v.get("cap_face_id")?.as_u64()?);
                let walls=ids(v.get("wall_ids")?)?;let base=ids(v.get("rim_edge_ids")?)?;
                let top=ids(v.get("cap_edge_ids")?)?;let signed=v.get("relative_height_mm")?.as_f64()?;
                let (base_kind,cap_kind)=match v.get("kind")?.as_str()?{
                    "island" if signed>0.&&signed<depth=>{kinds.insert(0);(Concave,Convex)},
                    "child_pocket" if signed<0.=>{kinds.insert(1);(Convex,Concave)},
                    _=>return None,
                };
                if !signed.is_finite()||!positive(v,"footprint_area_mm2")||
                    !(3..=64).contains(&walls.len())||base.len()!=walls.len()||top.len()!=walls.len()||
                    !parts.insert(cap)||walls.iter().any(|&id|!parts.insert(id))||
                    base.iter().any(|&id|!floor_edges.insert(id)||!native(id,d[0],&walls,base_kind))||
                    top.iter().copied().collect::<BTreeSet<_>>()!=g.face_edges(cap).iter().copied().collect()||
                    !top.iter().all(|&id|native(id,cap,&walls,cap_kind)){return None;}
            }
            for o in openings{
                kinds.insert(2);
                let bore=TopologyId(o.get("bore_face_id")?.as_u64()?);let edge=TopologyId(o.get("rim_edge_id")?.as_u64()?);
                if !h.contains(&bore)||!types(&[bore],SurfaceKind::Cylinder)||!supports.insert(bore)||
                    !floor_edges.insert(edge)||!boundary.insert(edge)||!native(edge,d[0],&[bore],Convex)||
                    !g.edges().get(&edge).is_some_and(|e|e.closed&&e.analytic_valid&&e.curve==crate::topology::brep_aag::CurveKind::Circle)||
                    !positive(o,"diameter_mm"){return None;}
            }
            let owned:BTreeSet<_>=d.iter().chain(p).copied().collect();
            let actual:BTreeSet<_>=owned.iter().flat_map(|id|g.face_edges(*id).iter().copied())
                .filter(|id|g.edge_faces(*id).iter().filter(|f|owned.contains(f)).count()==1).collect();
            kinds.len()>=2&&parts==p.iter().copied().collect()&&supports==h.iter().copied().collect()&&
                floor_edges==g.face_edges(d[0]).iter().copied().collect()&&actual==boundary&&
                r.record.get("automation_eligible").and_then(|v|v.as_bool())==Some(false)
        }
        Family::NestedPocketCandidate=>{
            use EdgeAdjacencyKind::{Concave,Convex};
            if g.source()!=DihedralSource::Occt||d.len()!=1||h.len()!=1||p.len()>640||
                !types(d,SurfaceKind::Plane)||!types(p,SurfaceKind::Plane)||!types(h,SurfaceKind::Plane){return None;}
            let ids=|v:&serde_json::Value|->Option<Vec<TopologyId>>{v.as_array()?.iter().map(|x|x.as_u64().map(TopologyId)).collect()};
            let outer=ids(r.record.get("outer_wall_ids")?)?;
            let rim=ids(r.record.get("floor_outer_rim_ids")?)?;
            let mouth=ids(r.record.get("mouth_edge_ids")?)?;
            let children=r.record.get("children")?.as_array()?;
            if !(3..=64).contains(&outer.len())||rim.len()!=outer.len()||mouth.len()!=outer.len()||
                !(1..=8).contains(&children.len())||r.record.get("child_count")?.as_u64()!=Some(children.len() as u64){return None;}
            let positive=|v:&serde_json::Value,n:&str|v.get(n).and_then(|x|x.as_f64()).is_some_and(|x|x.is_finite()&&x>0.);
            let native=|edge:TopologyId,anchor:TopologyId,walls:&[TopologyId],kind|{
                let fs=g.edge_faces(edge);fs.len()==2&&fs.contains(&anchor)&&fs.iter().any(|f|walls.contains(f))&&g.dihedrals().get(&edge)==Some(&kind)
            };
            let mut parts:BTreeSet<_>=outer.iter().copied().collect();
            let mut floor_edges:BTreeSet<_>=rim.iter().copied().collect();
            if parts.len()!=outer.len()||floor_edges.len()!=rim.len()||
                !rim.iter().all(|&id|native(id,d[0],&outer,Concave))||
                !mouth.iter().all(|&id|native(id,h[0],&outer,Convex)){return None;}
            for child in children{
                let floor=TopologyId(child.get("floor_face_id")?.as_u64()?);
                let walls=ids(child.get("wall_ids")?)?;let top=ids(child.get("mouth_edge_ids")?)?;
                let bottom=ids(child.get("floor_edge_ids")?)?;
                if !(3..=64).contains(&walls.len())||top.len()!=walls.len()||bottom.len()!=walls.len()||
                    !positive(child,"additional_depth_mm")||!positive(child,"floor_area_mm2")||
                    !parts.insert(floor)||walls.iter().any(|&id|!parts.insert(id))||
                    top.iter().any(|&id|!floor_edges.insert(id)||!native(id,d[0],&walls,Convex))||
                    bottom.iter().copied().collect::<BTreeSet<_>>()!=g.face_edges(floor).iter().copied().collect()||
                    !bottom.iter().all(|&id|native(id,floor,&walls,Concave)){return None;}
            }
            let owned:BTreeSet<_>=d.iter().chain(p).copied().collect();
            let boundary:BTreeSet<_>=owned.iter().flat_map(|id|g.face_edges(*id).iter().copied())
                .filter(|id|g.edge_faces(*id).iter().filter(|f|owned.contains(f)).count()==1).collect();
            parts==p.iter().copied().collect()&&floor_edges==g.face_edges(d[0]).iter().copied().collect()&&
                boundary==mouth.iter().copied().collect()&&boundary.len()==mouth.len()&&positive(&r.record,"depth_mm")&&
                positive(&r.record,"floor_area_mm2")&&r.record.get("automation_eligible").and_then(|v|v.as_bool())==Some(false)
        }
        Family::PerforatedPocketCandidate=>{
            use EdgeAdjacencyKind::{Concave,Convex};
            if g.source()!=DihedralSource::Occt||d.len()!=1||!(3..=64).contains(&p.len())||
                !(2..=9).contains(&h.len())||!types(d,SurfaceKind::Plane)||!types(p,SurfaceKind::Plane){return None;}
            let host=TopologyId(r.record.get("mouth_host_id")?.as_u64()?);
            if !h.contains(&host)||!types(&[host],SurfaceKind::Plane){return None;}
            let ids=|name:&str|->Option<Vec<TopologyId>>{r.record.get(name)?.as_array()?.iter().map(|v|v.as_u64().map(TopologyId)).collect()};
            let outer=ids("floor_outer_rim_ids")?;let mouth=ids("mouth_edge_ids")?;
            let openings=r.record.get("openings")?.as_array()?;
            if outer.len()!=p.len()||mouth.len()!=p.len()||openings.len()+1!=h.len()||
                r.record.get("opening_count")?.as_u64()!=Some(openings.len() as u64){return None;}
            let native=|id:TopologyId,anchor:TopologyId,others:&[TopologyId],kind|{
                let fs=g.edge_faces(id);
                fs.len()==2&&fs.contains(&anchor)&&fs.iter().any(|f|others.contains(f))&&g.dihedrals().get(&id)==Some(&kind)
            };
            let mut floor_edges:BTreeSet<_>=outer.iter().copied().collect();
            let mut supports=BTreeSet::from([host]);let mut boundary:BTreeSet<_>=mouth.iter().copied().collect();
            if floor_edges.len()!=outer.len()||boundary.len()!=mouth.len()||
                !outer.iter().all(|&id|native(id,d[0],p,Concave))||!mouth.iter().all(|&id|native(id,host,p,Convex)){return None;}
            for o in openings{
                let bore=TopologyId(o.get("bore_face_id")?.as_u64()?);let edge=TopologyId(o.get("rim_edge_id")?.as_u64()?);
                if !h.contains(&bore)||!types(&[bore],SurfaceKind::Cylinder)||!supports.insert(bore)||
                    !floor_edges.insert(edge)||!boundary.insert(edge)||!native(edge,d[0],&[bore],Convex)||
                    !g.edges().get(&edge).is_some_and(|e|e.closed&&e.analytic_valid&&e.curve==crate::topology::brep_aag::CurveKind::Circle)||
                    !o.get("diameter_mm")?.as_f64().is_some_and(|x|x.is_finite()&&x>0.){return None;}
            }
            let owned:BTreeSet<_>=d.iter().chain(p).copied().collect();
            let actual:BTreeSet<_>=owned.iter().flat_map(|id|g.face_edges(*id).iter().copied())
                .filter(|id|g.edge_faces(*id).iter().filter(|f|owned.contains(f)).count()==1).collect();
            floor_edges==g.face_edges(d[0]).iter().copied().collect()&&actual==boundary&&
                r.record.get("automation_eligible").and_then(|v|v.as_bool())==Some(false)&&
                ["depth_mm","floor_area_mm2"].iter().all(|k|r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.))
        }
        Family::PartialBoreWallCandidate=>{
            g.source()==DihedralSource::Occt&&d.len()==1&&p.is_empty()&&h.is_empty()&&types(d,SurfaceKind::Cylinder)&&
                ["carrier_diameter_mm","axial_bounds_span_mm","tolerance_mm"].iter().all(|k|
                    r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.))&&
                r.record.get("angular_bounds_span_rad").and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.&&x<=std::f64::consts::TAU+1e-6)&&
                r.record.get("interior_trim_samples").and_then(|v|v.as_u64()).is_some_and(|n|(12..=81).contains(&n))&&
                r.record.get("automation_eligible").and_then(|v|v.as_bool())==Some(false)
        }
        Family::BoreWall=>d.len()==1&&p.len()==flat_count&&h.is_empty()&&types(d,SurfaceKind::Cylinder),
        Family::ShaftWall=>d.len()==1&&p.is_empty()&&h.is_empty()&&types(d,SurfaceKind::Cylinder),
        Family::ConicalBlind|Family::Countersink|Family::CompoundBlind=>{
            let expected=if family==Family::CompoundBlind{3}else{2};
            d.len()==expected&&p.len()==flat_count&&h.is_empty()&&types(&d[..1],SurfaceKind::Cylinder)&&types(&d[1..],SurfaceKind::Cone)
        }
        Family::Counterbore|Family::SteppedBore=>d.len()>=2&&p.len()+1==d.len()+flat_count&&h.is_empty()&&
            types(d,SurfaceKind::Cylinder)&&types(p,SurfaceKind::Plane),
        Family::SteppedShaft=>d.len()>=2&&p.len()==d.len()+1&&h.is_empty()&&types(d,SurfaceKind::Cylinder)&&types(p,SurfaceKind::Plane),
        Family::RectangularRing=>d.len()==1&&p.len()==2&&h.len()==2&&types(d,SurfaceKind::Cylinder)&&types(p,SurfaceKind::Plane)&&types(h,SurfaceKind::Cylinder),
        Family::ExternalTaper=>d.len()==1&&p.is_empty()&&(1..=2).contains(&h.len())&&types(d,SurfaceKind::Cone)&&types(h,SurfaceKind::Cylinder),
        Family::VRecess=>d.len()==2&&p.is_empty()&&h.len()==2&&types(d,SurfaceKind::Cone)&&types(h,SurfaceKind::Cylinder),
        Family::RoundRecess|Family::InternalRoundRecess=>d.len()==1&&p.is_empty()&&h.len()==2&&types(d,SurfaceKind::Torus)&&types(h,SurfaceKind::Cylinder),
        Family::MixedExternalProfile|Family::MixedInternalProfile=>{
            d.len()>=2&&h.is_empty()&&types(p,SurfaceKind::Plane)&&d.iter().any(|id|g.nodes().get(id).is_some_and(|n|n.surface==SurfaceKind::Cylinder))&&
                d.iter().any(|id|g.nodes().get(id).is_some_and(|n|matches!(n.surface,SurfaceKind::Cone|SurfaceKind::Torus)))&&
                d.iter().all(|id|g.nodes().get(id).is_some_and(|n|match n.surface{SurfaceKind::Cylinder|SurfaceKind::Torus=>true,SurfaceKind::Cone=>family==Family::MixedExternalProfile,_=>false}))&&
                (family!=Family::MixedExternalProfile||p.len()>=2)
        }
        Family::OpenStraightSlot|Family::BlindEndSlot|Family::RectangularPocket=>{
            let wall_count=match family{Family::OpenStraightSlot=>2,Family::BlindEndSlot=>3,_=>4};
            let open=4-wall_count;
            d.len()==1&&p.len()==wall_count&&h.len()>=1+open&&types(d,SurfaceKind::Plane)&&types(p,SurfaceKind::Plane)&&types(h,SurfaceKind::Plane)&&
                r.record.get("open_end_count").and_then(|v|v.as_u64())==Some(open as u64)&&
                ["width_mm","axial_span_mm","depth_mm"].iter().all(|k|r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.0))
        }
        Family::RoundedPocketCandidate|Family::RoundedBlindEndSlotCandidate=>d.len()==1&&p.len()==(if family==Family::RoundedPocketCandidate{4}else{3})&&h.len()==(if family==Family::RoundedPocketCandidate{1}else{2})&&types(d,SurfaceKind::Plane)&&types(h,SurfaceKind::Plane)&&
            p.iter().filter(|id|g.nodes().get(id).is_some_and(|n|n.surface==SurfaceKind::Plane)).count()==2&&
            p.iter().filter(|id|g.nodes().get(id).is_some_and(|n|n.surface==SurfaceKind::Cylinder)).count()==(if family==Family::RoundedPocketCandidate{2}else{1})&&
            ["width_mm","straight_length_mm","depth_mm","end_radius_mm"].iter().all(|k|r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.0)),
        Family::AxialKeyseatCandidate=>d.len()==1&&p.len()==2&&h.len()==1&&types(d,SurfaceKind::Plane)&&types(p,SurfaceKind::Plane)&&types(h,SurfaceKind::Cylinder)&&
            (r.record.get("external_material_verified").and_then(|v|v.as_bool())==Some(false)||
                r.record.get("external_material_verified").and_then(|v|v.as_bool())==Some(true)&&
                r.record.get("host_material_source").and_then(|v|v.as_str())==Some("OCCT_same_source_face"))&&
            r.record.get("end_shape_verified").and_then(|v|v.as_bool())==Some(false)&&
            ["width_mm","straight_length_mm","host_radius_mm","wall_height_mm"].iter().all(|k|r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.)),
        Family::RoundedThroughSlotCandidate=>d.len()==2&&p.len()==2&&h.len()==2&&types(d,SurfaceKind::Plane)&&types(p,SurfaceKind::Cylinder)&&types(h,SurfaceKind::Plane)&&
            r.record.get("mouth_count").and_then(|v|v.as_u64())==Some(2)&&
            r.record.get("has_floor").and_then(|v|v.as_bool())==Some(false)&&
            ["width_mm","straight_length_mm","thickness_mm","end_radius_mm"].iter().all(|k|r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.)),
        Family::ConvexPolygonPocket=>d.len()==1&&(3..=64).contains(&p.len())&&h.len()==1&&types(d,SurfaceKind::Plane)&&types(p,SurfaceKind::Plane)&&types(h,SurfaceKind::Plane)&&
            r.record.get("side_count").and_then(|v|v.as_u64())==Some(p.len() as u64)&&
            r.record.get("open_end_count").and_then(|v|v.as_u64())==Some(0)&&
            ["depth_mm","floor_area_mm2"].iter().all(|k|r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.)),
        Family::IslandPocketCandidate=>{
            use crate::topology::EdgeAdjacencyKind::{Concave,Convex};
            if g.source()!=DihedralSource::Occt||d.len()!=1||h.len()!=1||p.len()>640||
                !types(d,SurfaceKind::Plane)||!types(p,SurfaceKind::Plane)||!types(h,SurfaceKind::Plane){return None;}
            let ids=|v:&serde_json::Value|->Option<Vec<TopologyId>>{v.as_array()?.iter().map(|x|x.as_u64().map(TopologyId)).collect()};
            let outer=ids(r.record.get("outer_wall_ids")?)?;
            let floor_rim=ids(r.record.get("floor_outer_rim_ids")?)?;
            let mouth=ids(r.record.get("mouth_edge_ids")?)?;
            let islands=r.record.get("islands")?.as_array()?;
            let depth=r.record.get("depth_mm")?.as_f64()?;
            let area=r.record.get("floor_area_mm2")?.as_f64()?;
            if !(3..=64).contains(&outer.len())||floor_rim.len()!=outer.len()||mouth.len()!=outer.len()||
                !(1..=8).contains(&islands.len())||!depth.is_finite()||depth<=0.||!area.is_finite()||area<=0.||
                r.record.get("island_count")?.as_u64()!=Some(islands.len() as u64){return None;}
            let mut parts:BTreeSet<_>=outer.iter().copied().collect();
            let mut floor_edges:BTreeSet<_>=floor_rim.iter().copied().collect();
            let native=|id:TopologyId,anchor:TopologyId,walls:&[TopologyId],kind|{
                let fs=g.edge_faces(id);
                fs.len()==2&&fs.contains(&anchor)&&fs.iter().any(|f|walls.contains(f))&&g.dihedrals().get(&id)==Some(&kind)
            };
            if parts.len()!=outer.len()||floor_edges.len()!=floor_rim.len()||
                !floor_rim.iter().all(|&id|native(id,d[0],&outer,Concave))||
                !mouth.iter().all(|&id|native(id,h[0],&outer,Convex)){return None;}
            for v in islands{
                let cap=TopologyId(v.get("cap_face_id")?.as_u64()?);
                let walls=ids(v.get("wall_ids")?)?;let base=ids(v.get("base_rim_ids")?)?;
                let height=v.get("height_mm")?.as_f64()?;let area=v.get("base_area_mm2")?.as_f64()?;
                if !(3..=64).contains(&walls.len())||walls.len()!=base.len()||
                    !height.is_finite()||height<=0.||height>=depth||!area.is_finite()||area<=0.||
                    !parts.insert(cap)||walls.iter().any(|&id|!parts.insert(id))||
                    base.iter().any(|&id|!floor_edges.insert(id)||!native(id,d[0],&walls,Concave))||
                    g.face_edges(cap).len()!=walls.len()||
                    !g.face_edges(cap).iter().all(|&id|native(id,cap,&walls,Convex)){return None;}
            }
            let owned:BTreeSet<_>=d.iter().chain(p).copied().collect();
            let boundary:BTreeSet<_>=owned.iter().flat_map(|id|g.face_edges(*id).iter().copied())
                .filter(|id|g.edge_faces(*id).iter().filter(|f|owned.contains(f)).count()==1).collect();
            parts==p.iter().copied().collect()&&floor_edges==g.face_edges(d[0]).iter().copied().collect()&&
                boundary==mouth.iter().copied().collect()&&boundary.len()==mouth.len()&&
                r.record.get("automation_eligible").and_then(|v|v.as_bool())==Some(false)
        }
        Family::MultilevelStepCandidate=>{
            use crate::topology::EdgeAdjacencyKind::{Concave,Convex};
            if g.source()!=DihedralSource::Occt||!(2..=14).contains(&d.len())||p.len()!=d.len()+1||h.len()!=5||
                !types(d,SurfaceKind::Plane)||!types(p,SurfaceKind::Plane)||!types(h,SurfaceKind::Plane){return None;}
            let caps=r.record.get("end_cap_ids")?.as_array()?.iter()
                .map(|v|v.as_u64().map(TopologyId)).collect::<Option<Vec<_>>>()?;
            let dims=|name:&str,n:usize|->Option<Vec<f64>>{
                let v=r.record.get(name)?.as_array()?.iter().map(|x|x.as_f64()).collect::<Option<Vec<_>>>()?;
                (v.len()==n&&v.iter().all(|x|x.is_finite()&&*x>0.)).then_some(v)
            };
            let heights=dims("terrace_heights_mm",p.len())?;
            let steps=dims("step_heights_mm",d.len())?;
            let _widths=dims("terrace_widths_mm",p.len())?;
            let native=|a,b,kind|{let e=g.shared_edges(a,b);e.len()==1&&g.dihedrals().get(&e[0])==Some(&kind)};
            let strips:Vec<_>=d.iter().chain(p).chain(&h[..3]).copied().collect();
            caps.as_slice()==&h[3..]&&caps.iter().all(|&cap|g.face_edges(cap).len()==strips.len()&&
                strips.iter().all(|&id|native(id,cap,Convex)))&&
                d.iter().enumerate().all(|(i,&id)|native(id,p[i],Concave)&&native(id,p[i+1],Convex))&&
                native(h[0],h[1],Convex)&&native(h[0],h[2],Convex)&&
                (native(p[0],h[1],Convex)&&native(*p.last()?,h[2],Convex)||
                 native(p[0],h[2],Convex)&&native(*p.last()?,h[1],Convex))&&
                heights.windows(2).zip(&steps).all(|(w,s)|w[1]>w[0]&&((w[1]-w[0])-s).abs()<=1e-6*s.max(1.))&&
                r.record.get("datum_face_id")?.as_u64()==Some(h[0].0)&&
                r.record.get("level_count")?.as_u64()==Some(p.len() as u64)&&
                r.record.get("span_mm")?.as_f64().is_some_and(|x|x.is_finite()&&x>0.)&&
                r.record.get("automation_eligible").and_then(|v|v.as_bool())==Some(false)
        }
        Family::StraightRibCandidate=>{
            use crate::topology::EdgeAdjacencyKind::{Concave,Convex};
            if g.source()!=DihedralSource::Occt||d.len()!=1||p.len()!=2||h.len()!=4||
                !types(d,SurfaceKind::Plane)||!types(p,SurfaceKind::Plane)||!types(h,SurfaceKind::Plane){return None;}
            let caps=r.record.get("end_cap_ids")?.as_array()?.iter()
                .map(|v|v.as_u64().map(TopologyId)).collect::<Option<Vec<_>>>()?;
            let native=|a,b,kind|{let e=g.shared_edges(a,b);e.len()==1&&g.dihedrals().get(&e[0])==Some(&kind)};
            caps.as_slice()==&h[2..]&&native(d[0],p[0],Convex)&&native(d[0],p[1],Convex)&&
                native(p[0],h[0],Concave)&&native(p[1],h[1],Concave)&&
                caps.iter().all(|&cap|d.iter().chain(p).chain(&h[..2]).all(|&id|native(id,cap,Convex)))&&
                r.record.get("automation_eligible").and_then(|v|v.as_bool())==Some(false)&&
                ["width_mm","span_mm","height_mm"].iter().all(|k|r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.))
        }
        Family::OpenStepCandidate=>{
            use crate::topology::EdgeAdjacencyKind::{Concave,Convex};
            if g.source()!=DihedralSource::Occt||d.len()!=1||p.len()!=1||h.len()!=3||
                !types(d,SurfaceKind::Plane)||!types(p,SurfaceKind::Plane)||!types(h,SurfaceKind::Plane){return None;}
            let caps=r.record.get("end_cap_ids")?.as_array()?.iter()
                .map(|v|v.as_u64().map(TopologyId)).collect::<Option<Vec<_>>>()?;
            let native=|a,b,kind|{let e=g.shared_edges(a,b);e.len()==1&&g.dihedrals().get(&e[0])==Some(&kind)};
            caps.as_slice()==&h[1..]&&native(d[0],p[0],Concave)&&native(d[0],h[0],Convex)&&
                caps.iter().all(|&cap|[d[0],p[0],h[0]].into_iter().all(|id|native(id,cap,Convex)))&&
                r.record.get("automation_eligible").and_then(|v|v.as_bool())==Some(false)&&
                ["width_mm","span_mm","height_mm"].iter().all(|k|r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.))
        }
        Family::NonconvexPolygonPocket|Family::PolygonBossCandidate=>{
            let raised=family==Family::PolygonBossCandidate;
            let ids=|name:&str|->Option<Vec<TopologyId>>{
                r.record.get(name)?.as_array()?.iter().map(|x|x.as_u64().map(TopologyId)).collect()
            };
            if g.source()!=DihedralSource::Occt||d.len()!=1||h.len()!=1||!(3..=64).contains(&p.len())||
                !types(d,SurfaceKind::Plane)||!types(p,SurfaceKind::Plane)||!types(h,SurfaceKind::Plane){return None;}
            let lower=ids(if raised{"cap_rim_ids"}else{"floor_rim_ids"})?;
            let upper=ids(if raised{"base_rim_ids"}else{"top_rim_ids"})?;
            let lower_set:BTreeSet<_>=lower.iter().copied().collect();
            let upper_set:BTreeSet<_>=upper.iter().copied().collect();
            let owned:BTreeSet<_>=d.iter().chain(p).copied().collect();
            let boundary:BTreeSet<_>=owned.iter().flat_map(|id|g.face_edges(*id).iter().copied())
                .filter(|id|g.edge_faces(*id).iter().filter(|f|owned.contains(f)).count()==1).collect();
            let cap_kind=if raised{crate::topology::EdgeAdjacencyKind::Convex}else{crate::topology::EdgeAdjacencyKind::Concave};
            let host_kind=if raised{crate::topology::EdgeAdjacencyKind::Concave}else{crate::topology::EdgeAdjacencyKind::Convex};
            let corners:BTreeSet<_>=p.iter().flat_map(|id|g.face_edges(*id).iter().copied())
                .filter(|id|g.edge_faces(*id).len()==2&&g.edge_faces(*id).iter().all(|f|p.contains(f))).collect();
            let reflex=corners.iter().filter(|id|g.dihedrals().get(*id)==Some(&host_kind)).count();
            lower.len()==p.len()&&lower_set.len()==p.len()&&upper.len()==p.len()&&upper_set.len()==p.len()&&
                lower_set==g.face_edges(d[0]).iter().copied().collect()&&upper_set==boundary&&
                lower_set.is_disjoint(&upper_set)&&corners.len()==p.len()&&
                lower.iter().all(|id|g.dihedrals().get(id)==Some(&cap_kind)&&g.edge_faces(*id).iter().any(|f|p.contains(f)))&&
                upper.iter().all(|id|g.dihedrals().get(id)==Some(&host_kind)&&g.edge_faces(*id).contains(&h[0]))&&
                corners.iter().all(|id|matches!(g.dihedrals().get(id),Some(k) if *k==cap_kind||*k==host_kind))&&
                (raised||reflex>0)&&r.record.get("reflex_corner_count").and_then(|v|v.as_u64())==Some(reflex as u64)&&
                r.record.get("side_count").and_then(|v|v.as_u64())==Some(p.len() as u64)&&
                r.record.get("open_end_count").and_then(|v|v.as_u64())==Some(0)&&
                r.record.get("automation_eligible").and_then(|v|v.as_bool())==Some(false)&&
                (if raised{["height_mm","cap_area_mm2"]}else{["depth_mm","floor_area_mm2"]}).iter()
                    .all(|k|r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.))
        }
        Family::FoldedRectangularPocketCandidate=>{
            let ids=|name:&str|->Option<Vec<TopologyId>>{
                r.record.get(name)?.as_array()?.iter().map(|x|x.as_u64().map(TopologyId)).collect()
            };
            let walls=ids("wall_ids")?;let transitions=ids("transition_ids")?;let rim=ids("mouth_edge_ids")?;
            let owned:BTreeSet<_>=d.iter().chain(p).copied().collect();
            let parts:BTreeSet<_>=walls.iter().chain(&transitions).copied().collect();
            let boundary:BTreeSet<_>=owned.iter().flat_map(|id|g.face_edges(*id).iter().copied()).filter(|id|
                g.edge_faces(*id).iter().filter(|f|owned.contains(f)).count()==1).collect();
            g.source()==DihedralSource::Occt&&d.len()==1&&h.len()==1&&walls.len()==4&&!transitions.is_empty()&&
                parts.len()==walls.len()+transitions.len()&&parts==p.iter().copied().collect()&&
                types(d,SurfaceKind::Plane)&&types(&walls,SurfaceKind::Plane)&&types(h,SurfaceKind::Plane)&&
                transitions.iter().all(|id|g.nodes().get(id).is_some_and(|n|matches!(n.surface,SurfaceKind::Plane|SurfaceKind::Cylinder)))&&
                rim.len()>=4&&rim.len()==boundary.len()&&boundary==rim.iter().copied().collect()&&
                rim.iter().all(|id|g.edge_faces(*id).contains(&h[0]))&&
                r.record.get("complete_owned_boundary").and_then(|v|v.as_bool())==Some(true)&&
                r.record.get("automation_eligible").and_then(|v|v.as_bool())==Some(false)&&
                ["width_mm","common_length_mm","depth_mm"].iter().all(|k|r.record.get(*k).and_then(|v|v.as_f64()).is_some_and(|x|x.is_finite()&&x>0.))
        }
        Family::ParallelWallRecess=>false,
    };
    if !valid||!r.record.is_object(){return None;}
    if !indices_match(g,&r.defining_faces,&r.defining_face_indices)||
        !indices_match(g,&r.constituent_faces,&r.constituent_face_indices)||
        !indices_match(g,&r.host_faces,&r.host_face_indices)||
        !r.instance_face_groups.is_empty()||!r.instance_face_group_indices.is_empty(){return None;}
    // Only native producer conventions explicitly identify a bottom. A flat
    // cap classification without its mapped source ID cannot fill this role.
    let bottom=match family{
        _ if flat_bottom.is_some()=>flat_bottom.into_iter().collect(),
        Family::ConicalBlind if r.defining_faces.len()==2=>vec![r.defining_faces[1]],
        Family::CompoundBlind if r.defining_faces.len()==3=>vec![r.defining_faces[2]],
        Family::OpenStraightSlot|Family::BlindEndSlot|Family::RectangularPocket|Family::RoundedPocketCandidate|Family::RoundedBlindEndSlotCandidate|Family::ConvexPolygonPocket|Family::NonconvexPolygonPocket|Family::IslandPocketCandidate|Family::PerforatedPocketCandidate|Family::NestedPocketCandidate|Family::MixedPocketCandidate|Family::AxialKeyseatCandidate|Family::FoldedRectangularPocketCandidate=>vec![r.defining_faces[0]],
        _=>Vec::new(),
    };
    let bottom_type=if flat_bottom.is_some()||matches!(family,Family::OpenStraightSlot|Family::BlindEndSlot|Family::RectangularPocket|Family::RoundedPocketCandidate|Family::RoundedBlindEndSlotCandidate|Family::ConvexPolygonPocket|Family::NonconvexPolygonPocket|Family::IslandPocketCandidate|Family::PerforatedPocketCandidate|Family::NestedPocketCandidate|Family::MixedPocketCandidate|Family::AxialKeyseatCandidate|Family::FoldedRectangularPocketCandidate){SurfaceKind::Plane}else{SurfaceKind::Cone};
    if bottom.iter().any(|id|g.nodes().get(id).map(|n|n.surface)!=Some(bottom_type)){return None;}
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
    let refined=matches!(parent.key.family,OpenStraightSlot|BlindEndSlot|RectangularPocket|RoundedPocketCandidate|RoundedBlindEndSlotCandidate|ConvexPolygonPocket|NonconvexPolygonPocket|IslandPocketCandidate|PerforatedPocketCandidate|NestedPocketCandidate|MixedPocketCandidate|AxialKeyseatCandidate|FoldedRectangularPocketCandidate)&&child.key.family==ParallelWallRecess&&parent.key.defining==child.key.defining;
    if c.is_empty()||p.is_empty()||parent.key.solid!=child.key.solid||parent.inconsistent_duplicate||child.inconsistent_duplicate||(!refined&&p.len()<=c.len())||
        !c.is_subset(p)||!child.key.hosts.iter().all(|id|p.contains(id)||parent.key.hosts.contains(id)){return false;}
    refined||matches!((parent.key.family,child.key.family),
        (IslandPocketCandidate,PolygonBossCandidate)|
        (NestedPocketCandidate|MixedPocketCandidate,RectangularPocket|ConvexPolygonPocket|NonconvexPolygonPocket)|
        (MixedPocketCandidate,PolygonBossCandidate)|
        (ConicalBlind|Countersink|CompoundBlind|Counterbore|SteppedBore,BoreWall)|
        (CompoundBlind,ConicalBlind|Countersink)|
        (SteppedShaft,ShaftWall|RectangularRing)|
        (VRecess,ExternalTaper)|
        (MixedExternalProfile,ShaftWall|ExternalTaper|SteppedShaft|RectangularRing|VRecess|RoundRecess)|
        (MixedInternalProfile,BoreWall|SteppedBore|Counterbore|InternalRoundRecess))
}
// Traverse native manifold edges once, join only the two owning-face
// postings. Shared hosts do not create contact evidence. A pair sharing
// owned faces remains an overlap/containment case, not an independent
// boundary-contact case. Budget failure discards the entire contact set.
fn boundary_contacts(g:&BrepAag,instances:&[Instance],owned:&[BTreeSet<TopologyId>],
    limit:usize)->Option<Vec<InstanceContact>>{
    if g.source()!=DihedralSource::Occt{return Some(Vec::new());}
    let mut postings=BTreeMap::<TopologyId,Vec<usize>>::new();
    for (i,v) in instances.iter().enumerate(){
        if v.inconsistent_duplicate{continue;}
        for &id in &owned[i]{postings.entry(id).or_default().push(i);}
    }
    let mut result=BTreeMap::<(usize,usize),Vec<ContactEdge>>::new();
    let mut work=0usize;
    for (&edge,attr) in g.edges(){
        if attr.topology!=EdgeTopology::Manifold||!attr.analytic_valid||attr.faces.len()!=2||!attr.tolerance.is_finite()||attr.tolerance<0.0{continue;}
        let Some(&kind)=g.dihedrals().get(&edge)else{continue;};
        if kind==EdgeAdjacencyKind::Unknown{continue;}
        let [f,c]=[attr.faces[0],attr.faces[1]];
        let (Some(left),Some(right))=(postings.get(&f),postings.get(&c))else{continue;};
        for &i in left{
            for &j in right{
                if work>=limit{return None;}work+=1;
                if i==j||instances[i].key.solid!=instances[j].key.solid||
                    !owned[i].is_disjoint(&owned[j]){continue;}
                let a=i.min(j);let b=i.max(j);
                let faces=if i<j{[f,c]}else{[c,f]};
                // Opposite face ownership is unique for disjoint sets.
                result.entry((a,b)).or_default().push(ContactEdge{edge,faces,kind});
            }
        }
    }
    Some(result.into_iter().map(|((a,b),edges)|InstanceContact{a,b,edges}).collect())
}

pub fn build(g:&BrepAag,records:&[SupportingEvidenceRecord],recesses:&[RecessFloorCandidate],scale:f64,
    pair_limit:usize)->Inventory{
    let mut out=Inventory{relations_complete:true,..Inventory::default()};
    let mut map=BTreeMap::new();
    for r in records{
        match from_record(g,r){Some(v)=>insert(&mut map,v,&mut out.duplicates),None=>out.rejected+=1}
    }
    // Preserve alternatives per floor, not just the last family in sort
    // order. Only verified planar recess families suppress the seed; other
    // families remain candidates and are related by explicit containment.
    let mut refined=BTreeMap::<TopologyId,Vec<Vec<TopologyId>>>::new();
    for v in map.values().filter(|v|matches!(v.key.family,Family::OpenStraightSlot|Family::BlindEndSlot|Family::RectangularPocket|Family::ConvexPolygonPocket|Family::NonconvexPolygonPocket)&&!v.inconsistent_duplicate){
        refined.entry(v.key.defining[0]).or_default().push(v.key.constituent.clone());
    }
    for r in recesses{
        if refined.get(&r.floor).is_some_and(|alternatives|alternatives.iter().any(|walls|r.walls.iter().all(|id|walls.contains(id)))){continue;}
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
    if let Some(contacts)=boundary_contacts(g,&out.instances,&owned,pair_limit){
        out.contacts=contacts;out.contacts_complete=true;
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
    fn graph()->BrepAag{
        use cad_ir::topology::{BRepTopology,BRepFace,BRepEdge,BRepWire,BRepShell,BRepSolid,CurveGeometry,SurfaceGeometry,Point3,Direction3,Orientation,ParameterRange,WireRole};
        let ids=[1u64,2,3];
        let wires=vec![
            BRepWire{id:TopologyId(21),edges:vec![TopologyId(10),TopologyId(11)],edge_uses:Vec::new(),is_closed:true},
            BRepWire{id:TopologyId(22),edges:vec![TopologyId(10),TopologyId(12)],edge_uses:Vec::new(),is_closed:true},
            BRepWire{id:TopologyId(23),edges:vec![TopologyId(11),TopologyId(12)],edge_uses:Vec::new(),is_closed:true},
        ];
        let faces=ids.iter().map(|&i|BRepFace{id:TopologyId(i),wires:vec![TopologyId(i+20)],wire_roles:vec![WireRole::Outer],
            edge_curves:Vec::new(),uv_bounds:None,u_periodic:false,v_periodic:false,
            surface:if i==1{SurfaceGeometry::Cylinder{origin:Point3([0.0;3]),axis:Direction3([0.0,0.0,1.0]),radius:2.0}}
                else if i==2{SurfaceGeometry::Cone{origin:Point3([0.0;3]),axis:Direction3([0.0,0.0,1.0]),semi_angle:0.5}}
                else{SurfaceGeometry::Plane{origin:Point3([0.0;3]),normal:Direction3([0.0,0.0,1.0])}},
            orientation:Orientation::Forward,tolerance:1.0e-7,material_index:None}).collect();
        let edges=(10..13).map(|id|BRepEdge{id:TopologyId(id),vertices:Vec::new(),
            curve:CurveGeometry::Line{origin:Point3([0.0;3]),direction:Direction3([1.0,0.0,0.0])},
            range:ParameterRange{start:0.0,end:1.0},orientation:Orientation::Forward,tolerance:1.0e-7,is_closed:false}).collect();
        let brep=BRepTopology{vertices:Vec::new(),edges,wires,faces,loops:Vec::new(),coedges:Vec::new(),
            shells:vec![BRepShell{id:TopologyId(40),faces:ids.into_iter().map(TopologyId).collect(),is_closed:true}],
            solids:vec![BRepSolid{id:TopologyId(41),shells:vec![TopologyId(40)]}],
            regions:Vec::new(),bodies:Vec::new(),compounds:Vec::new()};
        BrepAag::index(&brep).unwrap()
    }
    fn record(family:&str,faces:Vec<TopologyId>,indices:Vec<usize>,evidence_index:usize)->SupportingEvidenceRecord{
        SupportingEvidenceRecord{evidence_index,family_record_index:0,family:family.into(),
            record:serde_json::json!({"diameter_mm":4.0}),
            defining_face_indices:indices,constituent_face_indices:Vec::new(),host_face_indices:Vec::new(),
            instance_face_group_indices:Vec::new(),defining_faces:faces,constituent_faces:Vec::new(),
            host_faces:Vec::new(),instance_face_groups:Vec::new()}
    }
    #[test]
    fn inventory_checks_source_indices_roles_and_relation_budget(){
        let g=graph();
        let wall=record("native_bore_wall",vec![TopologyId(1)],vec![0],0);
        let blind=record("native_conical_blind",vec![TopologyId(1),TopologyId(2)],vec![0,1],1);
        let wrong=record("native_bore_wall",vec![TopologyId(1)],vec![2],2);
        let wrong_surface=record("native_conical_blind",vec![TopologyId(1),TopologyId(3)],vec![0,2],3);
        let inventory=build(&g,&[wall.clone(),blind.clone(),wrong,wrong_surface],&[],1.0,100);
        assert_eq!(inventory.instances.len(),2);assert_eq!(inventory.rejected,2);
        assert_eq!(inventory.relations.len(),1);assert_eq!(inventory.relations[0].kind,RelationKind::Contains);
        let parent=&inventory.instances[inventory.relations[0].a];
        assert_eq!(parent.key.bottom,vec![TopologyId(2)]);
        let no_relations=build(&g,&[wall,blind],&[],1.0,0);
        assert_eq!(no_relations.instances.len(),2);assert!(!no_relations.relations_complete);
        assert!(no_relations.relations.is_empty());
    }
    #[test]
    fn partial_bore_inventory_does_not_promote_unverified_depth_or_end_state(){
        let mut g=graph();
        g.set_dihedrals(&BTreeMap::new(),DihedralSource::Occt);
        let mut r=record("native_partial_bore_wall_candidate",vec![TopologyId(1)],vec![0],0);
        r.record=serde_json::json!({"carrier_diameter_mm":4.,"axial_bounds_span_mm":8.,
            "angular_bounds_span_rad":3.,"tolerance_mm":1e-7,"interior_trim_samples":24,
            "automation_eligible":false});
        let v=build(&g,&[r.clone()],&[],1.,100);
        assert_eq!(v.instances.len(),1);
        assert_eq!(v.instances[0].key.family,Family::PartialBoreWallCandidate);
        assert!(v.instances[0].key.bottom.is_empty());
        assert!(v.instances[0].parameters.get("bore_kind").is_none());
        let mut bad=r.clone();bad.record["automation_eligible"]=serde_json::json!(true);
        assert!(build(&g,&[bad],&[],1.,100).instances.is_empty());
        let mut bad=r.clone();bad.record["interior_trim_samples"]=serde_json::json!(11);
        assert!(build(&g,&[bad],&[],1.,100).instances.is_empty());
        g.set_dihedrals(&BTreeMap::new(),DihedralSource::Legacy);
        assert!(build(&g,&[r],&[],1.,100).instances.is_empty());
    }

    #[test]
    fn contacts_require_distinct_owned_faces_native_edges_and_complete_budget(){
        use EdgeAdjacencyKind::{Concave,Convex,Unknown};
        let mut g=graph();
        let labels=BTreeMap::from([(TopologyId(10),Concave),(TopologyId(11),Convex),(TopologyId(12),Unknown)]);
        g.set_dihedrals(&labels,DihedralSource::Occt);
        let a=instance(Family::BoreWall,&[1],&[],&[3]);
        let b=instance(Family::ConicalBlind,&[2],&[],&[3]);
        let c=instance(Family::RectangularPocket,&[3],&[],&[]);
        let rows=vec![a,b,c];
        let owned:Vec<_>=rows.iter().map(Instance::owned).collect();
        let hits=boundary_contacts(&g,&rows,&owned,100).unwrap();
        assert_eq!(hits.len(),2);
        assert_eq!((hits[0].a,hits[0].b),(0,1));
        assert_eq!(hits[0].edges,vec![ContactEdge{edge:TopologyId(10),
            faces:[TopologyId(1),TopologyId(2)],kind:Concave}]);
        assert_eq!(hits[1].edges[0].edge,TopologyId(11));
        assert!(boundary_contacts(&g,&rows,&owned,1).is_none());
        let mut cross=rows.clone();cross[1].key.solid=TopologyId(999);
        assert_eq!(boundary_contacts(&g,&cross,&owned,100).unwrap().len(),1);
        let mut overlap=rows.clone();overlap[1].key.constituent.push(TopologyId(1));
        let owned:Vec<_>=overlap.iter().map(Instance::owned).collect();
        assert!(boundary_contacts(&g,&overlap,&owned,100).unwrap().iter().all(|r|(r.a,r.b)!=(0,1)));
        let mut bad=rows.clone();bad[1].inconsistent_duplicate=true;
        let owned:Vec<_>=bad.iter().map(Instance::owned).collect();
        assert_eq!(boundary_contacts(&g,&bad,&owned,100).unwrap().len(),1);
        g.set_dihedrals(&labels,DihedralSource::Legacy);
        assert!(boundary_contacts(&g,&rows,&owned,100).unwrap().is_empty());
    }
    #[test]
    fn evidence_grades_distinguish_overlap_partial_and_incomplete_search(){
        let mut inv=Inventory{instances:vec![
            instance(Family::PartialBoreWallCandidate,&[1],&[],&[]),
            instance(Family::RectangularPocket,&[2],&[],&[]),
            instance(Family::RectangularPocket,&[3],&[],&[])],
            relations_complete:true,producers_complete:true,contacts_complete:true,bore_links_complete:true,
            bore_groups_complete:true,bore_recess_contacts_complete:true,..Inventory::default()};
        assert_eq!(evidence_grades(&inv),vec![EvidenceGrade::Partial,EvidenceGrade::GeometricCandidate,EvidenceGrade::GeometricCandidate]);
        inv.relations.push(Relation{a:1,b:2,kind:RelationKind::UnresolvedOverlap,shared:vec![TopologyId(9)]});
        assert_eq!(evidence_grades(&inv),vec![EvidenceGrade::Partial,EvidenceGrade::Conflict,EvidenceGrade::Conflict]);
        inv.contacts_complete=false;
        assert_eq!(evidence_grades(&inv),vec![EvidenceGrade::SearchIncomplete,EvidenceGrade::Conflict,EvidenceGrade::Conflict]);
    }

    #[test]
    fn evaluation_export_marks_producer_failure_even_with_complete_relation_search(){
        let g=graph();
        let mut inv=Inventory{relations_complete:true,contacts_complete:true,bore_links_complete:true,
            bore_groups_complete:true,bore_recess_contacts_complete:true,..Inventory::default()};
        inv.resolution=Some(resolve(&inv,100));
        assert_eq!(evaluation_export(&g,&inv,Some(7))["complete"],false);
        inv.producers_complete=true;
        assert_eq!(evaluation_export(&g,&inv,Some(7))["complete"],true);
    }

    #[test]
    fn resolution_propagates_child_conflict_without_erasing_unrelated_siblings(){
        use Disposition::*;
        let mut inv=Inventory{instances:vec![
            instance(Family::MixedInternalProfile,&[1,2,3,4],&[],&[]),
            instance(Family::SteppedBore,&[1,2],&[],&[]),
            instance(Family::BoreWall,&[1],&[],&[]),
            instance(Family::BoreWall,&[3],&[],&[]),
            instance(Family::RectangularPocket,&[1,8],&[],&[]),
            instance(Family::RectangularPocket,&[9],&[],&[])],
            relations_complete:true,..Inventory::default()};
        let relation=|a,b,kind,faces:&[u64]|Relation{a,b,kind,shared:faces.iter().copied().map(TopologyId).collect()};
        inv.relations=vec![
            relation(0,1,RelationKind::Contains,&[1,2]),
            relation(0,2,RelationKind::Contains,&[1]),
            relation(0,3,RelationKind::Contains,&[3]),
            relation(1,2,RelationKind::Contains,&[1]),
        ];
        let clean=resolve(&inv,1000);
        assert!(clean.complete);
        assert_eq!(clean.dispositions,vec![PrimaryCandidate,ContainedComponent,ContainedComponent,
            ContainedComponent,PrimaryCandidate,PrimaryCandidate]);
        assert!(clean.conflicts.is_empty());
        inv.relations.extend([
            relation(0,4,RelationKind::UnresolvedOverlap,&[1]),
            relation(1,4,RelationKind::UnresolvedOverlap,&[1]),
            relation(2,4,RelationKind::UnresolvedOverlap,&[1]),
        ]);
        let resolved=resolve(&inv,1000);
        assert!(resolved.complete);
        assert_eq!(resolved.dispositions,vec![UnresolvedConflict,UnresolvedConflict,UnresolvedConflict,
            PrimaryCandidate,UnresolvedConflict,PrimaryCandidate]);
        assert_eq!(resolved.conflicts.len(),1);
        assert_eq!(resolved.conflicts[0].members,vec![0,1,2,4]);
        assert_eq!(resolved.conflicts[0].shared_faces,vec![TopologyId(1)]);
        let before=resolved.clone();inv.relations.reverse();
        assert_eq!(resolve(&inv,1000),before);
        assert!(!resolve(&inv,0).complete);
        inv.relations_complete=false;
        let failed=resolve(&inv,1000);
        assert_eq!(failed.dispositions,vec![SearchIncomplete;6]);
        assert!(failed.conflicts.is_empty());
    }
    #[test]
    fn resolution_quarantines_duplicate_and_ambiguous_parent_claims(){
        use Disposition::*;
        let mut inv=Inventory{instances:vec![
            instance(Family::SteppedBore,&[1,2],&[],&[]),
            instance(Family::Counterbore,&[1,3],&[],&[]),
            instance(Family::BoreWall,&[1],&[],&[]),
            instance(Family::BoreWall,&[7],&[],&[])],
            relations_complete:true,..Inventory::default()};
        inv.relations=vec![
            Relation{a:0,b:2,kind:RelationKind::Contains,shared:vec![TopologyId(1)]},
            Relation{a:1,b:2,kind:RelationKind::Contains,shared:vec![TopologyId(1)]},
            Relation{a:0,b:1,kind:RelationKind::UnresolvedOverlap,shared:vec![TopologyId(1)]},
        ];
        inv.instances[3].inconsistent_duplicate=true;
        let resolved=resolve(&inv,1000);
        assert!(resolved.complete);
        assert_eq!(resolved.dispositions,vec![UnresolvedConflict,UnresolvedConflict,PrimaryCandidate,UnresolvedConflict]);
        assert_eq!(resolved.conflicts.len(),2);
        assert!(resolved.conflicts.iter().any(|g|g.members==vec![3]&&g.duplicate_parameters));
        inv.relations[2].shared=vec![TopologyId(99)];
        assert!(!resolve(&inv,1000).complete);
        inv.relations[2].shared=vec![TopologyId(1)];inv.relations[2].b=99;
        assert!(!resolve(&inv,1000).complete);
    }

    #[test]
    fn known_parent_contains_component_but_not_unrelated_overlap(){
        let p=instance(Family::SteppedShaft,&[1,2,3],&[4,5],&[]);
        let c=instance(Family::RectangularRing,&[2],&[4,5],&[1,3]);
        assert!(contains(&p,&c,&p.owned(),&c.owned()));
        let other=instance(Family::SteppedBore,&[2],&[],&[]);
        assert!(!contains(&p,&other,&p.owned(),&other.owned()));
        let mut cross=c.clone();cross.key.solid=TopologyId(999);
        assert!(!contains(&p,&cross,&p.owned(),&cross.owned()));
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
