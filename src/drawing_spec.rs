//! Sparse Spec JSON configuration (Draftwright-style): a small file that sets
//! sheet size / scale / title block fields / tolerance, view omission, the
//! baseline-or-chain dimension scheme, hole table policy and annotation style.
//! Unknown keys are ignored so specs written for newer versions still load.
use crate::drawing_sheet::{AnnotationStyle, Paper, SheetOptions, SheetScale};
use serde_json::{json, Value};

#[derive(Clone, Debug, Default)]
pub(crate) struct DrawingSpec {
    pub(crate) name: String,
    pub(crate) paper: Option<Paper>,
    pub(crate) landscape: Option<bool>,
    pub(crate) scale: Option<SheetScale>,
    pub(crate) omit_views: Vec<String>,
    pub(crate) dimension_scheme: Option<String>,
    pub(crate) hole_table: Option<String>,
    pub(crate) title: Option<SpecTitle>,
    pub(crate) style: Option<AnnotationStyle>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct SpecTitle {
    pub(crate) drawing_number: Option<String>,
    pub(crate) title: Option<String>,
    pub(crate) author: Option<String>,
    pub(crate) checker: Option<String>,
    pub(crate) material: Option<String>,
    pub(crate) revision: Option<String>,
    pub(crate) tolerance: Option<String>,
    pub(crate) fit: Option<String>,
}

fn text_of(value: &Value, key: &str) -> Option<String> {
    value.get(key).and_then(Value::as_str).map(str::trim).filter(|s| !s.is_empty()).map(str::to_owned)
}

/// Normalize a scheme token; returns `None` for unknown values.
pub(crate) fn normalize_scheme(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "auto" | "native" | "pmi" => Some("auto".into()),
        "baseline" | "ordinate" => Some("baseline".into()),
        "chain" | "continuous" => Some("chain".into()),
        _ => None,
    }
}

pub(crate) fn normalize_hole_table(raw: &str) -> Option<String> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "auto" | "default" => Some("auto".into()),
        "always" | "on" | "yes" => Some("always".into()),
        "off" | "none" | "no" => Some("off".into()),
        _ => None,
    }
}

fn scheme_label(scheme: &str) -> &'static str {
    match scheme { "baseline" => "基线（自最小边）", "chain" => "链式（相邻连续）", _ => "自动（仅原版 PMI）" }
}

impl DrawingSpec {
    pub(crate) fn scheme_label(scheme: &str) -> &'static str { scheme_label(scheme) }

    pub(crate) fn from_json(value: &Value) -> Result<Self, String> {
        if !value.is_object() { return Err("Spec 必须是 JSON 对象".into()); }
        let mut spec = Self { name: text_of(value, "name").unwrap_or_default(), ..Self::default() };
        if let Some(sheet) = value.get("sheet") {
            if let Some(size) = text_of(sheet, "size").or_else(|| text_of(sheet, "paper")) {
                let paper = Paper::from_label(&size.to_ascii_uppercase()).ok_or_else(|| format!("不支持的图幅：{size}"))?;
                spec.paper = Some(paper);
            }
            if let Some(landscape) = sheet.get("landscape").and_then(Value::as_bool) { spec.landscape = Some(landscape); }
            if let Some(scale) = text_of(sheet, "scale") {
                let scale = if scale == "auto" || scale == "自动适配" { SheetScale::Auto } else {
                    SheetScale::from_label(&scale).ok_or_else(|| format!("不支持的比例：{scale}"))?
                };
                spec.scale = Some(scale);
            }
            if let Some(title) = sheet.get("title") {
                let mut parsed = SpecTitle::default();
                parsed.drawing_number = text_of(title, "drawing_number").or_else(|| text_of(title, "number"));
                parsed.title = text_of(title, "title").or_else(|| text_of(title, "name"));
                parsed.author = text_of(title, "author").or_else(|| text_of(title, "drawn_by"));
                parsed.checker = text_of(title, "checker").or_else(|| text_of(title, "checked_by"));
                parsed.material = text_of(title, "material");
                parsed.revision = text_of(title, "revision").or_else(|| text_of(title, "rev"));
                parsed.tolerance = text_of(title, "tolerance").or_else(|| text_of(title, "general_tolerance"));
                parsed.fit = text_of(title, "fit").or_else(|| text_of(title, "fit_note"));
                spec.title = Some(parsed);
            }
        }
        if let Some(views) = value.get("views") {
            let mut omit = Vec::new();
            let flag_off = |key: &str, target: &mut Vec<String>, labels: &[&str]| {
                if views.get(key).and_then(Value::as_bool) == Some(false) {
                    target.extend(labels.iter().map(|s| s.to_string()));
                }
            };
            flag_off("iso", &mut omit, &["等轴测"]);
            flag_off("side", &mut omit, &["右视图", "左视图"]);
            flag_off("top", &mut omit, &["俯视图", "仰视图"]);
            flag_off("front", &mut omit, &["主视图"]);
            if let Some(list) = views.get("omit").and_then(Value::as_array) {
                for item in list { if let Some(label) = item.as_str().map(str::trim).filter(|s| !s.is_empty()) { omit.push(label.to_owned()); } }
            }
            omit.sort(); omit.dedup();
            spec.omit_views = omit;
        }
        if let Some(raw) = value.get("dimension_scheme").and_then(Value::as_str).or_else(|| value.get("dimension_schemes").and_then(|v| v.as_str().or_else(|| v.get("default").and_then(Value::as_str)))) {
            spec.dimension_scheme = Some(normalize_scheme(raw).ok_or_else(|| format!("不支持的尺寸方案：{raw}"))?);
        }
        if let Some(raw) = value.get("hole_table").and_then(Value::as_str) {
            spec.hole_table = Some(normalize_hole_table(raw).ok_or_else(|| format!("不支持的孔表策略：{raw}"))?);
        }
        if let Some(style) = value.get("style").filter(|v| v.is_object()) {
            spec.style = Some(AnnotationStyle::from_json(style));
        }
        Ok(spec)
    }

    /// Apply the sparse spec onto sheet options. `title` optionally overrides
    /// the part name used for the title block (returned to the caller).
    pub(crate) fn apply(&self, options: &mut SheetOptions) -> Option<String> {
        if let Some(paper) = self.paper { options.paper = paper; }
        if let Some(landscape) = self.landscape { options.landscape = landscape; }
        if let Some(scale) = self.scale { options.scale = scale; }
        options.omit_views = self.omit_views.clone();
        if let Some(scheme) = &self.dimension_scheme { options.dimension_scheme = scheme.clone(); }
        if let Some(hole_table) = &self.hole_table { options.hole_table = hole_table.clone(); }
        // Style first, then title fields override tolerance / fit when present
        // so `sheet.title.tolerance` always wins over the style block.
        if let Some(style) = &self.style { options.style = style.clone(); }
        if let Some(title) = &self.title {
            if let Some(v) = &title.drawing_number { options.drawing_number = v.clone(); }
            if let Some(v) = &title.author { options.author = v.clone(); }
            if let Some(v) = &title.checker { options.checker = v.clone(); }
            if let Some(v) = &title.material { options.material = v.clone(); }
            if let Some(v) = &title.revision { options.revision = v.clone(); }
            if let Some(v) = &title.tolerance { options.style.general_tolerance = v.clone(); }
            if let Some(v) = &title.fit { options.style.fit_note = v.clone(); }
        }
        self.title.as_ref().and_then(|t| t.title.clone())
    }

    /// Serialize current options back into the same sparse spec shape.
    pub(crate) fn to_json(options: &SheetOptions) -> Value {
        json!({
            "name": "Drafton exported spec",
            "sheet": {
                "size": options.paper.label(),
                "landscape": options.landscape,
                "scale": if options.scale == SheetScale::Auto { "auto".to_string() } else { options.scale.label().to_string() },
                "title": {
                    "drawing_number": options.drawing_number,
                    "author": options.author,
                    "checker": options.checker,
                    "material": options.material,
                    "revision": options.revision,
                    "tolerance": options.style.general_tolerance,
                    "fit": options.style.fit_note,
                }
            },
            "views": {
                "iso": !options.omit_views.iter().any(|l| l == "等轴测"),
                "omit": options.omit_views,
            },
            "dimension_scheme": options.dimension_scheme,
            "hole_table": options.hole_table,
            "style": options.style.to_json(),
        })
    }

    pub(crate) fn load(path: &std::path::Path) -> Result<Self, String> {
        let bytes = std::fs::read(path).map_err(|e| format!("读取 Spec 失败：{e}"))?;
        let value: Value = serde_json::from_slice(&bytes).map_err(|e| format!("Spec JSON 无效：{e}"))?;
        Self::from_json(&value)
    }

    pub(crate) fn save(&self, options: &SheetOptions, path: &std::path::Path) -> Result<(), String> {
        let bytes = serde_json::to_vec_pretty(&Self::to_json(options)).map_err(|e| e.to_string())?;
        std::fs::write(path, bytes).map_err(|e| format!("写入 Spec 失败：{e}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spec_parses_sheet_views_title_tolerance_and_style() {
        let spec = DrawingSpec::from_json(&json!({
            "name": "plate",
            "sheet": {"size": "A4", "landscape": false, "scale": "1:5", "title": {"drawing_number": "A-102", "material": "45 钢", "tolerance": "ISO 2768-m", "fit": "ISO 286-2"}},
            "views": {"iso": false, "side": false, "omit": ["俯视图"]},
            "dimension_scheme": "baseline",
            "hole_table": "always",
            "style": {"dimension_decimals": 1, "balloon_enabled": true}
        })).unwrap();
        let mut options = SheetOptions::default();
        let title = spec.apply(&mut options);
        assert!(title.is_none());
        assert_eq!(options.paper, Paper::A4);
        assert!(!options.landscape);
        assert_eq!(options.scale, SheetScale::Fifth);
        assert_eq!(options.drawing_number, "A-102");
        assert_eq!(options.material, "45 钢");
        assert_eq!(options.style.general_tolerance, "ISO 2768-m");
        assert_eq!(options.style.fit_note, "ISO 286-2");
        assert!(options.omit_views.contains(&"等轴测".to_string()));
        assert!(options.omit_views.contains(&"右视图".to_string()));
        assert!(options.omit_views.contains(&"俯视图".to_string()));
        assert_eq!(options.dimension_scheme, "baseline");
        assert_eq!(options.hole_table, "always");
        assert_eq!(options.style.dimension_decimals, 1);
        assert!(options.style.balloon_enabled);
    }

    #[test]
    fn spec_rejects_unknown_size_scale_and_scheme() {
        assert!(DrawingSpec::from_json(&json!({"sheet": {"size": "B7"}})).is_err());
        assert!(DrawingSpec::from_json(&json!({"sheet": {"scale": "1:3"}})).is_err());
        assert!(DrawingSpec::from_json(&json!({"dimension_scheme": "spiral"})).is_err());
    }

    #[test]
    fn spec_export_roundtrips_through_json() {
        let mut options = SheetOptions::default();
        options.paper = Paper::A2;
        options.drawing_number = "DWG-9".into();
        options.omit_views = vec!["等轴测".into()];
        options.dimension_scheme = "chain".into();
        options.hole_table = "off".into();
        options.style.general_tolerance = "GB/T 1804-c".into();
        options.style.bom_enabled = true;
        let value = DrawingSpec::to_json(&options);
        let spec = DrawingSpec::from_json(&value).unwrap();
        let mut loaded = SheetOptions::default();
        spec.apply(&mut loaded);
        assert_eq!(loaded.paper, Paper::A2);
        assert_eq!(loaded.drawing_number, "DWG-9");
        assert_eq!(loaded.omit_views, vec!["等轴测".to_string()]);
        assert_eq!(loaded.dimension_scheme, "chain");
        assert_eq!(loaded.hole_table, "off");
        assert_eq!(loaded.style.general_tolerance, "GB/T 1804-c");
        assert!(loaded.style.bom_enabled);
    }
}
