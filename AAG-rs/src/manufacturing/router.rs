//! Manufacturing AI Router: process → task → capability → model state → predictor.
//!
//! A model is selected only when its registered process scope, prediction task,
//! input protocol, geometry capability, weights integrity and predictor status
//! all match. There is no implicit fallback to Process-GNN for non-CNC processes.

use crate::manufacturing::prediction::PredictionTask;
use crate::manufacturing::registry::{ModelStatus, ModelRegistry};
use crate::manufacturing::runtime::InferenceRuntime;
use serde::{Deserialize, Serialize};

/// Coarse manufacturing process candidates accepted by the router.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RouterProcess {
    CncMachining,
    SheetMetal,
    AdditiveManufacturing,
    InjectionMolding,
    InvestmentCasting,
    Hybrid,
    Unknown,
}

impl RouterProcess {
    pub fn from_id(value: &str) -> Self {
        match value.to_ascii_lowercase().replace('-', "_").as_str() {
            "cnc" | "cnc_machining" | "machining" => Self::CncMachining,
            "sheet" | "sheet_metal" | "bending" => Self::SheetMetal,
            "additive" | "additive_manufacturing" | "3d_printing" => Self::AdditiveManufacturing,
            "injection" | "injection_molding" | "molding" => Self::InjectionMolding,
            "casting" | "investment_casting" => Self::InvestmentCasting,
            "hybrid" => Self::Hybrid,
            _ => Self::Unknown,
        }
    }

    pub fn as_id(self) -> &'static str {
        match self {
            Self::CncMachining => "cnc_machining",
            Self::SheetMetal => "sheet_metal",
            Self::AdditiveManufacturing => "additive_manufacturing",
            Self::InjectionMolding => "injection_molding",
            Self::InvestmentCasting => "investment_casting",
            Self::Hybrid => "hybrid",
            Self::Unknown => "unknown",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RouteStatus {
    Ready,
    UnsupportedProcess,
    CapabilityGap,
    MissingParameters,
    ModelUnavailable,
    NotEvaluated,
}

/// Geometric capability contract required by a prediction task.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct TaskGeometryRequirements {
    pub exact_solid: bool,
    pub face_identity_map: bool,
    pub distance_query: bool,
    pub interference_query: bool,
}

impl TaskGeometryRequirements {
    pub fn for_task(task: PredictionTask) -> Self {
        match task {
            PredictionTask::ManufacturingProcess => Self {
                exact_solid: true,
                face_identity_map: true,
                ..Self::default()
            },
            PredictionTask::BendCollision | PredictionTask::UnfoldOverlap | PredictionTask::BendFeasibility => Self {
                exact_solid: true,
                face_identity_map: true,
                distance_query: true,
                interference_query: true,
            },
            _ => Self { exact_solid: true, ..Self::default() },
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RouteDecision {
    pub task: PredictionTask,
    pub process: RouterProcess,
    pub model_id: Option<String>,
    pub model_status: Option<ModelStatus>,
    pub status: RouteStatus,
    pub reason: String,
    pub requirements: TaskGeometryRequirements,
}

impl RouteDecision {
    pub fn not_evaluated(task: PredictionTask, process: RouterProcess, reason: impl Into<String>) -> Self {
        Self {
            task,
            process,
            model_id: None,
            model_status: None,
            status: RouteStatus::NotEvaluated,
            reason: reason.into(),
            requirements: TaskGeometryRequirements::for_task(task),
        }
    }

    pub fn is_ready(&self) -> bool {
        self.status == RouteStatus::Ready
    }
}

/// Evaluate all candidates for one task and select the single applicable model.
pub fn route(
    runtime: &InferenceRuntime,
    task: PredictionTask,
    process: RouterProcess,
    exact_solid: bool,
    face_identity_map: bool,
    distance_query: bool,
    interference_query: bool,
    parameters_present: bool,
) -> RouteDecision {
    let requirements = TaskGeometryRequirements::for_task(task);
    let caps_ok = (!requirements.exact_solid || exact_solid)
        && (!requirements.face_identity_map || face_identity_map)
        && (!requirements.distance_query || distance_query)
        && (!requirements.interference_query || interference_query);
    if !caps_ok {
        let mut decision = RouteDecision::not_evaluated(
            task,
            process,
            "几何能力不足（缺精确实体/面身份/距离或干涉查询），按 MissingInput/UnsupportedGeometry 跳过",
        );
        decision.status = RouteStatus::CapabilityGap;
        return decision;
    }
    if !parameters_present && task != PredictionTask::ManufacturingProcess {
        let mut decision = RouteDecision::not_evaluated(
            task,
            process,
            "缺少必要制造参数（材料/设备/方向/层厚等），按 MissingInput 跳过",
        );
        decision.status = RouteStatus::MissingParameters;
        return decision;
    }
    let process_id = process.as_id();
    let candidates: Vec<_> = runtime.registry().list().iter()
        .filter(|descriptor| descriptor.tasks.contains(&task))
        .collect();
    if candidates.is_empty() {
        return RouteDecision::not_evaluated(
            task,
            process,
            format!("模型注册表中没有支持任务 {} 的模型", task.key()),
        );
    }
    for descriptor in candidates {
        // 1. process scope (exact CNC-only scope for Process-GNN)
        if !descriptor.applicable_processes.iter().any(|p| p == process_id) {
            continue;
        }
        // 2. task applicability is already filtered; verify granularity contract
        if descriptor.granularity != task.granularity() {
            continue;
        }
        // 3. weights integrity + predictor presence + validation status
        let has_predictor = runtime.has_loader(&descriptor.id);
        let status = runtime.registry().status(&descriptor.id, has_predictor);
        if !status.is_runnable() {
            let mut decision = RouteDecision::not_evaluated(
                task,
                process,
                format!("模型 {} 状态：{}（{}）", descriptor.id, status.label_zh(), descriptor.notes),
            );
            decision.model_id = Some(descriptor.id.clone());
            decision.model_status = Some(status);
            decision.status = RouteStatus::ModelUnavailable;
            return decision;
        }
        return RouteDecision {
            task,
            process,
            model_id: Some(descriptor.id.clone()),
            model_status: Some(status),
            status: RouteStatus::Ready,
            reason: format!("已选择模型 {}（{}）", descriptor.id, status.label_zh()),
            requirements,
        };
    }
    let mut decision = RouteDecision::not_evaluated(
        task,
        process,
        format!("工艺 {} 不在已注册模型 {} 的适用范围内；不回退至不适用的 Process-GNN", process_id, task.key()),
    );
    decision.status = RouteStatus::UnsupportedProcess;
    decision
}

/// Convenience: inspect dynamic status of every registered model for UI.
pub fn model_statuses(runtime: &InferenceRuntime) -> Vec<(String, ModelStatus)> {
    runtime.registry().list().iter()
        .map(|descriptor| {
            let status = runtime.registry().status(&descriptor.id, runtime.has_loader(&descriptor.id));
            (descriptor.id.clone(), status)
        })
        .collect()
}

/// Derive router process from a DFM process string.
pub fn process_from_dfm(value: &str) -> RouterProcess {
    RouterProcess::from_id(value)
}

/// Check whether a process accepts the requested task (used by the UI to enable
/// controls dynamically from the registry instead of hardcoded disabled flags).
pub fn process_supports_task(
    runtime: &InferenceRuntime,
    process: RouterProcess,
    task: PredictionTask,
) -> bool {
    runtime.registry().list().iter().any(|descriptor| {
        descriptor.tasks.contains(&task)
            && descriptor.applicable_processes.iter().any(|p| p == process.as_id())
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::manufacturing::registry::ModelRegistry;

    fn runtime() -> InferenceRuntime {
        let dir = std::env::temp_dir().join(format!("aag-router-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        InferenceRuntime::new(ModelRegistry::builtin(&dir))
    }

    #[test]
    fn sheet_metal_never_routes_to_process_gnn() {
        let runtime = runtime();
        let decision = route(
            &runtime,
            PredictionTask::ManufacturingProcess,
            RouterProcess::SheetMetal,
            true, true, true, true, true,
        );
        assert_ne!(decision.status, RouteStatus::Ready);
        assert_eq!(decision.status, RouteStatus::UnsupportedProcess);
        assert!(decision.reason.contains("不回退"));
    }

    #[test]
    fn cnc_process_gnn_requires_exact_solid_and_face_identity() {
        let runtime = runtime();
        let decision = route(
            &runtime,
            PredictionTask::ManufacturingProcess,
            RouterProcess::CncMachining,
            false, false, false, false, true,
        );
        assert_eq!(decision.status, RouteStatus::CapabilityGap);
    }

    #[test]
    fn untrained_models_report_explicit_status() {
        let runtime = runtime();
        let statuses = model_statuses(&runtime);
        let bendfm = statuses.iter().find(|(id, _)| id == "bendfm-tool-collision").unwrap();
        assert_eq!(bendfm.1, ModelStatus::DatasetUnavailable);
        let virl = statuses.iter().find(|(id, _)| id == "virl-cnc-time").unwrap();
        assert_eq!(virl.1, ModelStatus::TaskHeadNotTrained);
    }
}
