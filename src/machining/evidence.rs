//! Shared source-face evidence contract; no dependency on legacy recognizers.
use cad_ir::topology::TopologyId;
use serde_json::Value;

#[derive(Clone, Debug)]
pub struct SupportingEvidenceRecord {
    pub evidence_index: usize,
    pub family_record_index: usize,
    pub family: String,
    pub record: Value,
    pub defining_face_indices: Vec<usize>,
    pub constituent_face_indices: Vec<usize>,
    pub host_face_indices: Vec<usize>,
    pub instance_face_group_indices: Vec<Vec<usize>>,
    pub defining_faces: Vec<TopologyId>,
    pub constituent_faces: Vec<TopologyId>,
    pub host_faces: Vec<TopologyId>,
    pub instance_face_groups: Vec<Vec<TopologyId>>,
}

