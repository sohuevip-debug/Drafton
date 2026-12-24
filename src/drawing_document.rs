//! Canonical editable engineering-drawing document model.
//!
//! The workspace keeps an egui-friendly presentation cache, while this module
//! owns the stable document contract used by save/reopen and future Ribbon
//! editing commands.  Geometry is stored as paper-space vectors and every
//! curve/annotation keeps its source identity.
use serde_json::{json, Value};

pub(crate) const SCHEMA: &str = "drafton.drawing.v2";

#[derive(Clone, Debug, Default)]
pub(crate) struct DrawingDocument {
    pub(crate) active_sheet: Option<u64>,
    pub(crate) next_sheet_id: u64,
    pub(crate) sheets: Vec<DrawingSheet>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct DrawingSheet {
    pub(crate) id: u64,
    pub(crate) title: String,
    pub(crate) paper_mm: [f64; 2],
    pub(crate) scale: String,
    pub(crate) template: DrawingTemplate,
    pub(crate) style: DrawingStyle,
    pub(crate) viewport: ViewportState,
    pub(crate) svg_cache: String,
    pub(crate) views: Vec<DrawingView>,
    pub(crate) annotations: Vec<DrawingAnnotation>,
    pub(crate) associations: Vec<DrawingAssociation>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct DrawingView {
    pub(crate) id: u64,
    pub(crate) parent_id: Option<u64>,
    pub(crate) geometry_id: Option<u64>,
    pub(crate) projection: String,
    pub(crate) position_mm: [f64; 2],
    pub(crate) scale: f64,
    pub(crate) curves: Vec<DrawingCurve>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct DrawingCurve {
    pub(crate) points_mm: Vec<[f64; 2]>,
    pub(crate) width_mm: f64,
    pub(crate) dash_mm: Option<[f64; 2]>,
    pub(crate) source: Option<SourceRef>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct DrawingAnnotation {
    pub(crate) id: String,
    pub(crate) kind: String,
    pub(crate) text: String,
    pub(crate) position_mm: [f64; 2],
    pub(crate) source: Option<SourceRef>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct DrawingStyle {
    pub(crate) line_width_mm: f64,
    pub(crate) hidden_dash_mm: f64,
    pub(crate) hidden_gap_mm: f64,
    pub(crate) text_height_mm: f64,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct DrawingTemplate {
    pub(crate) name: String,
    pub(crate) title_block: bool,
    pub(crate) frame: bool,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct DrawingAssociation {
    pub(crate) view_id: u64,
    pub(crate) geometry_id: u64,
    pub(crate) source: Option<SourceRef>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct ViewportState {
    pub(crate) zoom: f32,
    pub(crate) pan: [f32; 2],
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct SourceRef {
    pub(crate) kind: String,
    pub(crate) id: u64,
}

impl DrawingDocument {
    /// Upgrade the current workspace snapshot into the canonical v2 model.
    pub(crate) fn from_workspace_value(value: &Value) -> Result<Value, String> {
        if value.get("schema").and_then(Value::as_str) != Some("drafton.drawing.v1") {
            return Err("工程图工作区快照版本无效".into());
        }
        let raw_sheets = value
            .get("sheets")
            .and_then(Value::as_array)
            .ok_or("工程图工作区缺少 Sheet")?;
        let mut sheets = Vec::with_capacity(raw_sheets.len());
        for raw in raw_sheets {
            let id = raw.get("id").and_then(Value::as_u64).ok_or("Sheet ID 无效")?;
            let curves = raw
                .get("lines")
                .and_then(Value::as_array)
                .ok_or("Sheet 曲线缺失")?
                .iter()
                .map(|line| {
                    json!({
                        "points_mm": line.get("points").cloned().unwrap_or(Value::Array(Vec::new())),
                        "width_mm": line.get("width").cloned().unwrap_or(json!(0.25)),
                        "dash_mm": line.get("dash").cloned().unwrap_or(Value::Null),
                        "source": line.get("source").cloned().unwrap_or(Value::Null),
                        "view": line.get("view").cloned().unwrap_or(Value::Null)
                    })
                })
                .collect::<Vec<_>>();
            let annotations = raw
                .get("labels")
                .and_then(Value::as_array)
                .map(Vec::as_slice)
                .unwrap_or(&[])
                .iter()
                .enumerate()
                .filter_map(|(index,label)| {
                    if let Some(row) = label.as_array() {
                        return Some(json!({
                            "id": format!("sheet-{id}-label-{index}"),
                            "kind": "text",
                            "text": row.get(1).and_then(Value::as_str).unwrap_or(""),
                            "position_mm": row.first().cloned().unwrap_or(json!([0., 0.])),
                            "centered": row.get(2).and_then(Value::as_bool).unwrap_or(false),
                            "view": null,
                            "rotation_deg": 0.0,
                            "source": null
                        }));
                    }
                    if label.is_object() {
                        return Some(json!({
                            "id": format!("sheet-{id}-label-{index}"),
                            "kind": "text",
                            "text": label.get("text").and_then(Value::as_str).unwrap_or(""),
                            "position_mm": label.get("position").cloned().unwrap_or(json!([0., 0.])),
                            "centered": label.get("centred").and_then(Value::as_bool).unwrap_or(false),
                            "view": label.get("view").cloned().unwrap_or(Value::Null),
                            "rotation_deg": label.get("rotation_deg").cloned().unwrap_or(json!(0.0)),
                            "source": null
                        }));
                    }
                    None
                })
                .collect::<Vec<_>>();
            sheets.push(json!({
                "id": id,
                "title": raw.get("title").and_then(Value::as_str).unwrap_or("Sheet"),
                "paper_mm": raw.get("size_mm").cloned().unwrap_or(json!([420., 297.])),
                "scale": raw.get("scale_label").and_then(Value::as_str).unwrap_or("1:1"),
                "template": {"name":raw.get("template_name").and_then(Value::as_str).unwrap_or("Drafton default"),"title_block":raw.get("template_title_block").and_then(Value::as_bool).unwrap_or(true),"frame":raw.get("template_frame").and_then(Value::as_bool).unwrap_or(true)},
                "style": {"line_width_mm":0.25,"hidden_dash_mm":3.0,"hidden_gap_mm":1.5,"text_height_mm":3.5,"annotation":raw.get("style").cloned().unwrap_or(Value::Null)},
                "viewport": {"zoom":raw.get("zoom").cloned().unwrap_or(json!(1.0)),"pan":raw.get("pan").cloned().unwrap_or(json!([0.,0.]))},
                "svg_cache":raw.get("svg").cloned().unwrap_or(json!("")),
                "annotation_summary":raw.get("annotation_summary").cloned().unwrap_or(json!("")),
                "hatch_lines":raw.get("hatch_lines").cloned().unwrap_or(json!([])),
                "views": [{"id":1,"parent_id":null,"geometry_id":raw.get("geometry").cloned().unwrap_or(Value::Null),"projection":"workspace","position_mm":raw.get("view_position_mm").cloned().unwrap_or(json!([0.,0.])),"scale":raw.get("view_scale").cloned().unwrap_or(json!(1.0)),"rotation_deg":raw.get("view_rotation_deg").cloned().unwrap_or(json!(0.0)),"curves":curves}],
                "annotations": annotations,
                "associations": [],
                "paper": raw.get("paper").cloned().unwrap_or(Value::Null),
                "landscape": raw.get("landscape").cloned().unwrap_or(Value::Null),
                "first_angle": raw.get("first_angle").cloned().unwrap_or(Value::Null),
                "hidden": raw.get("hidden").cloned().unwrap_or(Value::Null),
                "centerlines": raw.get("centerlines").cloned().unwrap_or(Value::Null),
                "annotations_enabled": raw.get("annotations").cloned().unwrap_or(Value::Null),
                "backend": raw.get("backend").cloned().unwrap_or(Value::Null),
                "views_captions": raw.get("views").cloned().unwrap_or(Value::Null),
                "view_anchors": raw.get("view_anchors").cloned().unwrap_or(Value::Null),
                "view_bounds": raw.get("view_bounds").cloned().unwrap_or(Value::Null),
                "views_meta": raw.get("views_meta").cloned().unwrap_or(Value::Null),
                "selected_view": raw.get("selected_view").cloned().unwrap_or(Value::Null),
                "manual": raw.get("manual").cloned().unwrap_or(json!([])),
                "next_manual_id": raw.get("next_manual_id").cloned().unwrap_or(json!(0))
            }));
        }
        Ok(json!({"schema":SCHEMA,"active_sheet":value.get("active").cloned().unwrap_or(Value::Null),"next_sheet_id":value.get("next_id").cloned().unwrap_or(json!(0)),"sheets":sheets}))
    }

    /// Downgrade v2 to the presentation snapshot consumed by the current UI.
    pub(crate) fn to_workspace_value(value: &Value) -> Result<Value, String> {
        if value.get("schema").and_then(Value::as_str) != Some(SCHEMA) {
            return Err("工程图文档版本不受支持".into());
        }
        let raw_sheets = value.get("sheets").and_then(Value::as_array).ok_or("工程图文档缺少 Sheet")?;
        let mut sheets = Vec::with_capacity(raw_sheets.len());
        for raw in raw_sheets {
            let view = raw.get("views").and_then(Value::as_array).and_then(|views| views.first()).ok_or("Sheet 缺少视图")?;
            let curves = view.get("curves").cloned().unwrap_or(Value::Array(Vec::new()));
            let lines = curves.as_array().map(Vec::as_slice).unwrap_or(&[]).iter().map(|curve| json!({
                "points":curve.get("points_mm").cloned().unwrap_or(Value::Array(Vec::new())),
                "width":curve.get("width_mm").cloned().unwrap_or(json!(0.25)),
                "dash":curve.get("dash_mm").cloned().unwrap_or(Value::Null),
                "source":curve.get("source").cloned().unwrap_or(Value::Null),
                "view":curve.get("view").cloned().unwrap_or(Value::Null)
            })).collect::<Vec<_>>();
            sheets.push(json!({
                "id":raw.get("id").cloned().unwrap_or(json!(0)),
                "title":raw.get("title").cloned().unwrap_or(json!("Sheet")),
                "geometry":view.get("geometry_id").cloned().unwrap_or(Value::Null),
                "size_mm":raw.get("paper_mm").cloned().unwrap_or(json!([420.,297.])),
                "scale_label":raw.get("scale").cloned().unwrap_or(json!("1:1")),
                "labels":raw.get("annotations").and_then(Value::as_array).map(Vec::as_slice).unwrap_or(&[]).iter().map(|a|json!({"position":a.get("position_mm").cloned().unwrap_or(json!([0.,0.])),"text":a.get("text").cloned().unwrap_or(json!("")),"centred":a.get("centered").and_then(Value::as_bool).unwrap_or(false),"view":a.get("view").cloned().unwrap_or(Value::Null),"rotation_deg":a.get("rotation_deg").cloned().unwrap_or(json!(0.0))})).collect::<Vec<_>>(),
                "style":raw.get("style").and_then(|v|v.get("annotation")).cloned().unwrap_or(Value::Null),
                "annotation_summary":raw.get("annotation_summary").cloned().unwrap_or(json!("")),
                "svg":raw.get("svg_cache").cloned().unwrap_or(json!("")),
                "view_scale":view.get("scale").cloned().unwrap_or(json!(1.0)),
                "view_rotation_deg":view.get("rotation_deg").cloned().unwrap_or(json!(0.0)),
                "view_position_mm":view.get("position_mm").cloned().unwrap_or(json!([0.,0.])),
                "template_name":raw.get("template").and_then(|v|v.get("name")).cloned().unwrap_or(json!("Drafton default")),
                "template_frame":raw.get("template").and_then(|v|v.get("frame")).cloned().unwrap_or(json!(true)),
                "template_title_block":raw.get("template").and_then(|v|v.get("title_block")).cloned().unwrap_or(json!(true)),
                "lines":lines,
                "hatch_lines":raw.get("hatch_lines").cloned().unwrap_or(json!([])),
                "zoom":raw.get("viewport").and_then(|v|v.get("zoom")).cloned().unwrap_or(json!(1.0)),
                "pan":raw.get("viewport").and_then(|v|v.get("pan")).cloned().unwrap_or(json!([0.,0.])),
                "paper":raw.get("paper").cloned().unwrap_or(Value::Null),
                "landscape":raw.get("landscape").cloned().unwrap_or(Value::Null),
                "first_angle":raw.get("first_angle").cloned().unwrap_or(Value::Null),
                "hidden":raw.get("hidden").cloned().unwrap_or(Value::Null),
                "centerlines":raw.get("centerlines").cloned().unwrap_or(Value::Null),
                "annotations":raw.get("annotations_enabled").cloned().unwrap_or(Value::Null),
                "backend":raw.get("backend").cloned().unwrap_or(Value::Null),
                "views":raw.get("views_captions").cloned().unwrap_or(Value::Null),
                "view_anchors":raw.get("view_anchors").cloned().unwrap_or(Value::Null),
                "view_bounds":raw.get("view_bounds").cloned().unwrap_or(Value::Null),
                "views_meta":raw.get("views_meta").cloned().unwrap_or(Value::Null),
                "selected_view":raw.get("selected_view").cloned().unwrap_or(Value::Null),
                "manual":raw.get("manual").cloned().unwrap_or(json!([])),
                "next_manual_id":raw.get("next_manual_id").cloned().unwrap_or(json!(0))
            }));
        }
        Ok(json!({"schema":"drafton.drawing.v1","active":value.get("active_sheet").cloned().unwrap_or(Value::Null),"next_id":value.get("next_sheet_id").cloned().unwrap_or(json!(0)),"sheets":sheets}))
    }
}
