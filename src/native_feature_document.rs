//! Versioned native feature-result contract.
//!
//! This is deliberately independent from Quiddity records. During migration,
//! the two documents may be exported side by side for comparison, but an
//! original-engine record must not be silently relabeled as native output.
use std::collections::{BTreeMap, BTreeSet};
use cad_ir::{GeometryId, topology::TopologyId};
use serde_json::{json, Value};

pub(crate) const SCHEMA: &str = "drafton.native-feature-document.v1";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum EvidenceStatus { Verified, Partial, Ambiguous, Unsupported, Rejected }

impl EvidenceStatus {
    fn label(self) -> &'static str {
        match self { Self::Verified=>"verified", Self::Partial=>"partial", Self::Ambiguous=>"ambiguous", Self::Unsupported=>"unsupported", Self::Rejected=>"rejected" }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RecognitionEvidence {
    pub(crate) rule: String,
    pub(crate) detail: String,
    pub(crate) faces: Vec<TopologyId>,
    pub(crate) edges: Vec<TopologyId>,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FeatureRecord {
    pub(crate) id: u64,
    pub(crate) geometry_id: GeometryId,
    pub(crate) solid_id: Option<TopologyId>,
    pub(crate) family: String,
    pub(crate) kind: String,
    pub(crate) faces: Vec<TopologyId>,
    pub(crate) edges: Vec<TopologyId>,
    pub(crate) parameters: Value,
    pub(crate) parent: Option<u64>,
    pub(crate) children: Vec<u64>,
    pub(crate) status: EvidenceStatus,
    pub(crate) evidence: Vec<RecognitionEvidence>,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FeatureDocument {
    pub(crate) schema: String,
    pub(crate) geometry_id: GeometryId,
    pub(crate) topology_version: String,
    pub(crate) tolerance_version: String,
    pub(crate) recognizer_version: String,
    pub(crate) features: Vec<FeatureRecord>,
    pub(crate) face_ownership: BTreeMap<TopologyId, String>,
}

impl FeatureDocument {
    pub(crate) fn empty(geometry_id: GeometryId, topology_version: impl Into<String>) -> Self {
        Self { schema: SCHEMA.into(), geometry_id, topology_version: topology_version.into(), tolerance_version: "native-recognition-tolerance.v1".into(), recognizer_version: "native-recognition.v1".into(), features: Vec::new(), face_ownership: BTreeMap::new() }
    }

    pub(crate) fn validate(&self) -> Result<(), String> {
        if self.schema != SCHEMA || self.topology_version.trim().is_empty() || self.tolerance_version.trim().is_empty() || self.recognizer_version.trim().is_empty() { return Err("原生 FeatureDocument 版本字段无效".into()); }
        let mut ids = BTreeSet::new();
        for feature in &self.features {
            if feature.id == 0 || !ids.insert(feature.id) { return Err("原生特征 ID 重复或无效".into()); }
            if feature.family.trim().is_empty() || feature.kind.trim().is_empty() { return Err(format!("原生特征 {} 缺少 family/kind", feature.id)); }
            if !feature.parameters.is_object() && !feature.parameters.is_null() { return Err(format!("原生特征 {} 参数必须是对象", feature.id)); }
            if feature.faces.iter().any(|id| id.0 == 0) || feature.edges.iter().any(|id| id.0 == 0) { return Err(format!("原生特征 {} 引用了无效拓扑 ID", feature.id)); }
            if feature.parent.is_some_and(|parent| parent == feature.id) || feature.children.iter().any(|child| *child == feature.id) { return Err(format!("原生特征 {} 存在自引用", feature.id)); }
            for evidence in &feature.evidence {
                if evidence.rule.trim().is_empty() || evidence.detail.trim().is_empty() { return Err(format!("原生特征 {} 证据缺少规则或说明", feature.id)); }
            }
        }
        for feature in &self.features {
            if feature.parent.is_some_and(|parent| !ids.contains(&parent)) || feature.children.iter().any(|child| !ids.contains(child)) { return Err(format!("原生特征 {} 父子关系引用不存在", feature.id)); }
        }
        Ok(())
    }

    pub(crate) fn to_value(&self) -> Result<Value, String> {
        self.validate()?;
        Ok(json!({
            "schema": self.schema,
            "geometry_id": self.geometry_id.0,
            "topology_version": self.topology_version,
            "tolerance_version": self.tolerance_version,
            "recognizer_version": self.recognizer_version,
            "features": self.features.iter().map(|feature| json!({
                "id": feature.id,
                "solid_id": feature.solid_id.map(|id| id.0),
                "family": feature.family,
                "kind": feature.kind,
                "faces": feature.faces.iter().map(|id| id.0).collect::<Vec<_>>(),
                "edges": feature.edges.iter().map(|id| id.0).collect::<Vec<_>>(),
                "parameters": feature.parameters,
                "parent": feature.parent,
                "children": feature.children,
                "status": feature.status.label(),
                "evidence": feature.evidence.iter().map(|item| json!({"rule":item.rule,"detail":item.detail,"faces":item.faces.iter().map(|id|id.0).collect::<Vec<_>>(),"edges":item.edges.iter().map(|id|id.0).collect::<Vec<_>>() })).collect::<Vec<_>>()
            })).collect::<Vec<_>>(),
            "face_ownership": self.face_ownership.iter().map(|(id, role)| (id.0.to_string(), role)).collect::<BTreeMap<_,_>>()
        }))
    }
}
