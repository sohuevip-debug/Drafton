//! Drawing review / lint (Draftwright-style `review` categories) for a
//! generated sheet: incomplete, decision, readability and advisory.
//! Pure paper-space checks on the same `Page` / `SheetOptions` used to render
//! SVG and the viewport; nothing here invents geometry or dimensions.
use crate::drawing_export::text_width_mm;
use crate::drawing_sheet::{SheetOptions, SheetScale};
use crate::drawing_workspace::Page;
use serde_json::{json, Value};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ReviewSeverity { Incomplete, Decision, Readability, Advisory }

impl ReviewSeverity {
    pub(crate) const ALL: [Self; 4] = [Self::Incomplete, Self::Decision, Self::Readability, Self::Advisory];
    pub(crate) fn label(self) -> &'static str {
        match self { Self::Incomplete => "缺项", Self::Decision => "待决", Self::Readability => "可读性", Self::Advisory => "建议" }
    }
    pub(crate) fn key(self) -> &'static str {
        match self { Self::Incomplete => "incomplete", Self::Decision => "decision", Self::Readability => "readability", Self::Advisory => "advisory" }
    }
    pub(crate) fn color(self) -> egui::Color32 {
        match self {
            Self::Incomplete => egui::Color32::from_rgb(220, 80, 80),
            Self::Decision => egui::Color32::from_rgb(230, 150, 50),
            Self::Readability => egui::Color32::from_rgb(220, 190, 70),
            Self::Advisory => egui::Color32::from_rgb(130, 170, 220),
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) struct ReviewFinding {
    pub(crate) severity: ReviewSeverity,
    pub(crate) rule: &'static str,
    pub(crate) message: String,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct ReviewReport {
    pub(crate) findings: Vec<ReviewFinding>,
}

impl ReviewReport {
    fn push(&mut self, severity: ReviewSeverity, rule: &'static str, message: impl Into<String>) {
        self.findings.push(ReviewFinding { severity, rule, message: message.into() });
    }
    pub(crate) fn count(&self, severity: ReviewSeverity) -> usize {
        self.findings.iter().filter(|f| f.severity == severity).count()
    }
    pub(crate) fn is_clean(&self) -> bool {
        !self.findings.iter().any(|f| matches!(f.severity, ReviewSeverity::Incomplete | ReviewSeverity::Readability))
    }
    pub(crate) fn summary_line(&self) -> String {
        format!("缺项 {} · 待决 {} · 可读性 {} · 建议 {}",
            self.count(ReviewSeverity::Incomplete), self.count(ReviewSeverity::Decision),
            self.count(ReviewSeverity::Readability), self.count(ReviewSeverity::Advisory))
    }
    pub(crate) fn to_text(&self, title: &str) -> String {
        let mut out = format!("图纸检查：{title}\n{}\n", self.summary_line());
        for severity in ReviewSeverity::ALL {
            let items: Vec<_> = self.findings.iter().filter(|f| f.severity == severity).collect();
            if items.is_empty() { continue; }
            out.push_str(&format!("[{}]\n", severity.label()));
            for item in items { out.push_str(&format!("  - {}：{}\n", item.rule, item.message)); }
        }
        out
    }
    pub(crate) fn to_json(&self) -> Value {
        json!({
            "summary": self.summary_line(),
            "counts": {
                "incomplete": self.count(ReviewSeverity::Incomplete),
                "decision": self.count(ReviewSeverity::Decision),
                "readability": self.count(ReviewSeverity::Readability),
                "advisory": self.count(ReviewSeverity::Advisory),
            },
            "findings": self.findings.iter().map(|f| json!({"severity": f.severity.key(), "rule": f.rule, "message": f.message})).collect::<Vec<_>>()
        })
    }
}

struct LabelBox { x0: f64, x1: f64, y0: f64, y1: f64, text: String }

fn label_boxes(page: &Page, height: f64) -> Vec<LabelBox> {
    let mut boxes = Vec::with_capacity(page.labels.len());
    for label in &page.labels {
        let text = label.text.trim();
        if text.is_empty() { continue; }
        let width = text_width_mm(text, height);
        let vertical = label.rotation_deg.abs() > 45.0;
        let (w, h) = if vertical { (height, width) } else { (width, height) };
        let (x0, x1) = if label.centred { (label.position[0] - w * 0.5, label.position[0] + w * 0.5) } else { (label.position[0], label.position[0] + w) };
        let (y0, y1) = (label.position[1] - h * 0.5, label.position[1] + h * 0.5);
        boxes.push(LabelBox { x0, x1, y0, y1, text: text.to_owned() });
    }
    boxes
}

/// Run all review rules for one sheet. `options` supplies frame margins and
/// the annotation style captured on the sheet.
pub(crate) fn review_sheet(page: &Page, options: &SheetOptions, title: &str) -> ReviewReport {
    let mut report = ReviewReport::default();
    let [width, height] = options.paper.dimensions(options.landscape);
    let left = if options.frame { options.binding_margin_mm } else { 8. };
    let right = width - options.frame_margin_mm;
    let top = options.frame_margin_mm;
    let bottom = height - options.frame_margin_mm;
    let text_h = 3.5_f64;

    // ---- incomplete -------------------------------------------------------
    if page.views.is_empty() {
        report.push(ReviewSeverity::Incomplete, "incomplete.no_views", "图纸没有任何视图");
    }
    let trimmed_title = title.trim();
    if trimmed_title.is_empty() || trimmed_title == "Sheet" || trimmed_title.starts_with("图纸 ") {
        report.push(ReviewSeverity::Incomplete, "incomplete.missing_title", "缺少零件名称（标题栏名称仍为默认值）");
    }
    if options.drawing_number.trim().is_empty() {
        report.push(ReviewSeverity::Incomplete, "incomplete.missing_drawing_number", "标题栏缺少图号");
    }
    if options.material.trim().is_empty() {
        report.push(ReviewSeverity::Incomplete, "incomplete.missing_material", "标题栏缺少材料");
    }
    if options.author.trim().is_empty() || options.checker.trim().is_empty() {
        report.push(ReviewSeverity::Incomplete, "incomplete.missing_signoff", "标题栏缺少制图人或审核人");
    }
    if options.style.general_tolerance.trim().is_empty() {
        report.push(ReviewSeverity::Incomplete, "incomplete.missing_general_tolerance", "未填写一般公差等级（如 GB/T 1804-m）");
    }
    let summary = page.annotation_summary.as_str();
    if !page.views.is_empty() && (!options.annotations || summary.contains("尺寸关闭")) {
        report.push(ReviewSeverity::Incomplete, "incomplete.no_annotations", "未启用自动尺寸标注");
    } else if summary.contains("无满足当前视图证据的已放置标注") {
        report.push(ReviewSeverity::Incomplete, "incomplete.no_annotations", "当前视图没有已放置的尺寸标注");
    } else if summary.contains("尺寸 0/") {
        report.push(ReviewSeverity::Incomplete, "incomplete.dimension_unplaced", format!("原版尺寸未放置：{summary}"));
    }

    // ---- decision ---------------------------------------------------------
    if options.scale == SheetScale::Auto && !page.scale_label.is_empty() {
        report.push(ReviewSeverity::Decision, "decision.auto_scale", format!("比例由自动适配确定为 {}，请确认是否满足制图要求", page.scale_label));
    }
    if !page.backend.is_empty() && page.backend != "—" && page.backend != "Haecceity" {
        report.push(ReviewSeverity::Decision, "decision.reference_backend", format!("使用备用投影引擎 {}，需人工复核投影结果", page.backend));
    }
    if summary.contains("主要未放置原因") {
        report.push(ReviewSeverity::Decision, "decision.unplaced_reason", format!("部分原版尺寸未放置：{summary}"));
    }
    if !page.views.is_empty() && options.style.general_tolerance.trim().is_empty() {
        report.push(ReviewSeverity::Decision, "decision.general_tolerance", "需指定一般公差标准后才能作为制造图使用");
    }

    // ---- readability ------------------------------------------------------
    let boxes = label_boxes(page, text_h);
    // Title block occupies the bottom-right 180 x 28 mm cell.
    let title_block = if options.title_block {
        let tx0 = (width - options.frame_margin_mm - 180.).max(left);
        Some((tx0, right, bottom - 28., bottom))
    } else { None };
    for b in &boxes {
        if b.x0 < left - 0.5 || b.x1 > right + 0.5 || b.y0 < top - 0.5 || b.y1 > bottom + 0.5 {
            report.push(ReviewSeverity::Readability, "readability.label_outside_frame", format!("文字超出图框：{:?}", truncate(&b.text)));
        }
        if let Some((tx0, tx1, ty0, ty1)) = title_block {
            // The title block rows themselves are expected inside that cell.
            let inside_tb = b.x0 >= tx0 - 0.5 && b.x1 <= tx1 + 0.5 && b.y0 >= ty0 - 0.5 && b.y1 <= ty1 + 0.5;
            if !inside_tb {
                let ox = (b.x1.min(tx1) - b.x0.max(tx0)).max(0.);
                let oy = (b.y1.min(ty1) - b.y0.max(ty0)).max(0.);
                if ox * oy > 4.0 {
                    report.push(ReviewSeverity::Readability, "readability.label_over_title_block", format!("文字压住标题栏：{:?}", truncate(&b.text)));
                }
            }
        }
    }
    let mut overlaps = 0usize;
    'outer: for i in 0..boxes.len() {
        for j in (i + 1)..boxes.len() {
            let (a, b) = (&boxes[i], &boxes[j]);
            let ox = (a.x1.min(b.x1) - a.x0.max(b.x0)).max(0.);
            let oy = (a.y1.min(b.y1) - a.y0.max(b.y0)).max(0.);
            let overlap = ox * oy;
            let smaller = ((a.x1 - a.x0) * (a.y1 - a.y0)).min((b.x1 - b.x0) * (b.y1 - b.y0)).max(1e-6);
            if overlap > smaller * 0.15 && overlap > 1.0 {
                overlaps += 1;
                if overlaps <= 8 {
                    report.push(ReviewSeverity::Readability, "readability.label_overlap", format!("标注文字重叠：{:?} 与 {:?}", truncate(&a.text), truncate(&b.text)));
                }
                if overlaps >= 8 { break 'outer; }
            }
        }
    }
    if overlaps > 8 {
        report.push(ReviewSeverity::Readability, "readability.label_overlap", format!("另有 {} 处标注文字重叠", overlaps - 8));
    }
    // View bounds: inside the frame and not overlapping each other.
    let views: Vec<[[f64; 2]; 2]> = page.view_bounds.iter().copied().filter(|b| b[0].iter().chain(&b[1]).all(|v| v.is_finite())).collect();
    for (index, bounds) in views.iter().enumerate() {
        let name = page.views.get(index).map(String::as_str).unwrap_or("视图");
        if bounds[0][0] < left - 0.5 || bounds[1][0] > right + 0.5 || bounds[0][1] < top - 0.5 || bounds[1][1] > bottom + 0.5 {
            report.push(ReviewSeverity::Readability, "readability.view_outside_frame", format!("视图「{name}」超出图框"));
        }
        for (other_index, other) in views.iter().enumerate().skip(index + 1) {
            let ox = (bounds[1][0].min(other[1][0]) - bounds[0][0].max(other[0][0])).max(0.);
            let oy = (bounds[1][1].min(other[1][1]) - bounds[0][1].max(other[0][1])).max(0.);
            if ox > 0.5 && oy > 0.5 {
                let other_name = page.views.get(other_index).map(String::as_str).unwrap_or("视图");
                report.push(ReviewSeverity::Readability, "readability.view_overlap", format!("视图「{name}」与「{other_name}」重叠 {ox:.1}×{oy:.1} mm"));
            }
        }
    }
    // A native annotation longer than the view it belongs to is likely to spill
    // into the neighbouring view even if no other label collides yet.
    for b in &boxes {
        if b.text.chars().count() < 18 { continue; }
        if let Some(index) = page.view_bounds.iter().position(|bounds| {
            let cx = (bounds[0][0] + bounds[1][0]) * 0.5;
            let cy = (bounds[0][1] + bounds[1][1]) * 0.5;
            let (mx, my) = ((b.x0 + b.x1) * 0.5, (b.y0 + b.y1) * 0.5);
            mx >= bounds[0][0] - 30. && mx <= bounds[1][0] + 30. && my >= bounds[0][1] - 30. && my <= bounds[1][1] + 30. && (cx - mx).abs() < 200. && (cy - my).abs() < 200.
        }) {
            let span_x = page.view_bounds[index][1][0] - page.view_bounds[index][0][0];
            let width_box = if (b.y1 - b.y0) > (b.x1 - b.x0) { b.y1 - b.y0 } else { b.x1 - b.x0 };
            if width_box > span_x.max(10.0) * 1.2 {
                report.push(ReviewSeverity::Readability, "readability.label_wider_than_view", format!("标注文字明显宽于所属视图（{:.0} mm > {:.0} mm）：{:?}", width_box, span_x, truncate(&b.text)));
            }
        }
    }

    // ---- advisory ---------------------------------------------------------
    let style = &options.style;
    let mut missing_style = Vec::new();
    if !style.bom_enabled { missing_style.push("BOM 明细表"); }
    if !style.balloon_enabled { missing_style.push("引出序号"); }
    if !style.roughness_enabled { missing_style.push("其余表面粗糙度"); }
    if !style.fit_note.trim().is_empty() || !missing_style.is_empty() {
        if !missing_style.is_empty() {
            report.push(ReviewSeverity::Advisory, "advisory.style_extras", format!("尚未启用：{}（出图样式 → 标注样式）", missing_style.join("、")));
        }
    }
    if !options.centerlines && !page.views.is_empty() {
        report.push(ReviewSeverity::Advisory, "advisory.centerlines", "未启用中心线/中心标记");
    }
    report
}

fn truncate(text: &str) -> String {
    let mut out: String = text.chars().take(22).collect();
    if text.chars().count() > 22 { out.push('…'); }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing_sheet::AnnotationStyle;
    use crate::drawing_workspace::PageLabel;

    fn base_page() -> Page {
        let mut page = Page::default();
        page.size_mm = [420., 297.];
        page.scale_label = "1:10".into();
        page.backend = "Haecceity".into();
        page.views = vec!["主视图".into(), "俯视图".into()];
        page.view_bounds = vec![[[40., 120.], [160., 220.]], [[40., 40.], [160., 110.]]];
        page
    }

    fn complete_options() -> SheetOptions {
        let mut options = SheetOptions::default();
        options.drawing_number = "DWG-001".into();
        options.material = "45 钢".into();
        options.author = "张三".into();
        options.checker = "李四".into();
        options.annotations = true;
        options.centerlines = true;
        options.scale = SheetScale::Tenth;
        options.style = AnnotationStyle {
            general_tolerance: "GB/T 1804-m".into(),
            bom_enabled: true,
            balloon_enabled: true,
            roughness_enabled: true,
            ..AnnotationStyle::default()
        };
        options
    }

    #[test]
    fn complete_sheet_has_no_incomplete_or_readability_findings() {
        let mut page = base_page();
        page.annotation_summary = "尺寸 3/3 · REF 1 · 中心标记/轴线 2".into();
        page.labels.push(PageLabel { position: [100., 60.], text: "100".into(), centred: true, view: Some(0), rotation_deg: 0. });
        let report = review_sheet(&page, &complete_options(), "法兰盘");
        assert_eq!(report.count(ReviewSeverity::Incomplete), 0, "{:?}", report.findings);
        assert_eq!(report.count(ReviewSeverity::Readability), 0, "{:?}", report.findings);
        assert!(report.is_clean());
    }

    #[test]
    fn missing_metadata_and_annotations_are_incomplete() {
        let page = base_page();
        let mut options = SheetOptions::default();
        options.annotations = false;
        let report = review_sheet(&page, &options, "图纸 3");
        assert!(report.findings.iter().any(|f| f.rule == "incomplete.missing_title"));
        assert!(report.findings.iter().any(|f| f.rule == "incomplete.missing_drawing_number"));
        assert!(report.findings.iter().any(|f| f.rule == "incomplete.missing_material"));
        assert!(report.findings.iter().any(|f| f.rule == "incomplete.missing_general_tolerance"));
        assert!(report.findings.iter().any(|f| f.rule == "incomplete.no_annotations"));
        assert!(report.count(ReviewSeverity::Incomplete) >= 5);
    }

    #[test]
    fn overlapping_and_out_of_frame_labels_are_readability_findings() {
        let mut page = base_page();
        page.annotation_summary = "尺寸 3/3".into();
        page.labels.push(PageLabel { position: [100., 60.], text: "100".into(), centred: true, view: Some(0), rotation_deg: 0. });
        page.labels.push(PageLabel { position: [100.5, 60.2], text: "100".into(), centred: true, view: Some(0), rotation_deg: 0. });
        page.labels.push(PageLabel { position: [415., 10.], text: "OUTSIDE".into(), centred: false, view: None, rotation_deg: 0. });
        page.labels.push(PageLabel { position: [400., 280.], text: "标题栏区域文字".into(), centred: false, view: None, rotation_deg: 0. });
        let report = review_sheet(&page, &complete_options(), "法兰盘");
        assert!(report.findings.iter().any(|f| f.rule == "readability.label_overlap"));
        assert!(report.findings.iter().any(|f| f.rule == "readability.label_outside_frame"));
        assert!(report.findings.iter().any(|f| f.rule == "readability.label_over_title_block"));
    }

    #[test]
    fn overlapping_views_and_fallback_backend_are_reported() {
        let mut page = base_page();
        page.annotation_summary = "尺寸 3/3".into();
        page.backend = "OCCT".into();
        page.view_bounds[1] = [[50., 100.], [170., 180.]];
        let mut options = complete_options();
        options.scale = SheetScale::Auto;
        let report = review_sheet(&page, &options, "法兰盘");
        assert!(report.findings.iter().any(|f| f.rule == "readability.view_overlap"));
        assert!(report.findings.iter().any(|f| f.rule == "decision.reference_backend"));
        assert!(report.findings.iter().any(|f| f.rule == "decision.auto_scale"));
    }

    #[test]
    fn review_json_lists_counts_and_rules() {
        let page = base_page();
        let report = review_sheet(&page, &SheetOptions::default(), "图纸 1");
        let json = report.to_json();
        assert!(json["counts"]["incomplete"].as_u64().unwrap() > 0);
        assert!(json["findings"].as_array().unwrap().iter().any(|f| f["severity"] == "advisory"));
        let text = report.to_text("图纸 1");
        assert!(text.contains("[缺项]"));
    }
}
