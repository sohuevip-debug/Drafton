//! Paper-space presentation, independent of the native 3D camera.
//! Page/View separation inspired by FreeCAD TechDraw DrawPage, not copied
//! C++/Qt code. No recognition, HLR, or CAD geometry algorithms here.
use crate::machining::legacy_quiddity::{ProjectionSource, ProjectionView};
use crate::drawing_document::DrawingDocument;
use crate::drawing_export::{PrimLine, PrimText, SheetPrims, TextAnchor};
use crate::drawing_manual::{ManualAnnotation, ManualKind};
use egui::{Color32, Pos2, Sense, Stroke, Vec2};
use serde_json::{json, Value};
use std::fmt::Write as _;

#[derive(Clone, Debug)]
pub(crate) struct PageLabel {
    pub(crate) position: [f64; 2],
    pub(crate) text: String,
    pub(crate) centred: bool,
    /// Owning view object; `None` means the label belongs to the sheet itself.
    pub(crate) view: Option<usize>,
    /// Text rotation in degrees (clockwise, SVG convention); used by vertical
    /// dimension text. 0 means horizontal.
    pub(crate) rotation_deg: f32,
}

/// One independently movable 2D view object on a sheet.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ViewObject {
    pub(crate) name: String,
    pub(crate) kind: ProjectionView,
    /// Paper-space translation relative to the base layout anchor (mm, Y up).
    pub(crate) position_mm: [f64; 2],
    pub(crate) scale: f64,
    pub(crate) rotation_deg: f64,
    /// Associated projection parent view index.
    pub(crate) parent: Option<usize>,
    /// Paper-space unit axis along which an associated view stays aligned.
    pub(crate) axis: Option<[f64; 2]>,
    /// Explicit camera basis (toward, up) for `Custom` views.
    pub(crate) camera: Option<([f64; 3], [f64; 3])>,
}
impl ViewObject {
    pub(crate) fn from_caption(caption: &str) -> Self {
        let kind = ProjectionView::from_label(caption).unwrap_or(ProjectionView::Custom);
        Self {
            name: caption.to_owned(),
            kind,
            position_mm: [0., 0.],
            scale: 1.,
            rotation_deg: 0.,
            parent: None,
            axis: None,
            camera: None,
        }
    }
    pub(crate) fn is_identity(&self) -> bool {
        self.position_mm == [0., 0.] && self.scale == 1. && self.rotation_deg == 0.
    }
    /// Model-space paper right/up axes for this view direction.
    pub(crate) fn basis(&self) -> ([f64; 3], [f64; 3]) {
        let (toward, up) = self.camera.unwrap_or_else(|| self.kind.camera());
        let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        let norm = |v: [f64; 3]| {
            let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            if len > 1e-12 && len.is_finite() { [v[0] / len, v[1] / len, v[2] / len] } else { [1., 0., 0.] }
        };
        let x = norm(cross(up, toward));
        let y = norm(cross(toward, x));
        (x, y)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ProjectionSide { Up, Down, Left, Right }
impl ProjectionSide {
    pub(crate) const ALL: [Self; 4] = [Self::Up, Self::Down, Self::Left, Self::Right];
    pub(crate) fn label(self) -> &'static str {
        match self { Self::Up => "上方", Self::Down => "下方", Self::Left => "左侧", Self::Right => "右侧" }
    }
    pub(crate) fn vector(self) -> [f64; 2] {
        match self { Self::Up => [0., 1.], Self::Down => [0., -1.], Self::Left => [-1., 0.], Self::Right => [1., 0.] }
    }
    pub(crate) fn axis(self) -> [f64; 2] {
        match self { Self::Left | Self::Right => [1., 0.], Self::Up | Self::Down => [0., 1.] }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ViewAlign { Left, Right, Top, Bottom, CenterX, CenterY }
impl ViewAlign {
    pub(crate) const ALL: [Self; 6] = [Self::Left, Self::Right, Self::Top, Self::Bottom, Self::CenterX, Self::CenterY];
    pub(crate) fn label(self) -> &'static str {
        match self { Self::Left => "左对齐", Self::Right => "右对齐", Self::Top => "顶对齐", Self::Bottom => "底对齐", Self::CenterX => "水平居中", Self::CenterY => "垂直居中" }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct ViewTransform {
    anchor: [f64; 2],
    offset: [f64; 2],
    scale: f64,
    cos: f64,
    sin: f64,
}
impl ViewTransform {
    pub(crate) fn apply(self, p: [f64; 2]) -> [f64; 2] {
        let dx = (p[0] - self.anchor[0]) * self.scale;
        let dy = (p[1] - self.anchor[1]) * self.scale;
        [
            self.anchor[0] + self.offset[0] + dx * self.cos - dy * self.sin,
            self.anchor[1] + self.offset[1] + dx * self.sin + dy * self.cos,
        ]
    }
    pub(crate) fn inverse(self, p: [f64; 2]) -> [f64; 2] {
        let dx = p[0] - self.anchor[0] - self.offset[0];
        let dy = p[1] - self.anchor[1] - self.offset[1];
        let x = dx * self.cos + dy * self.sin;
        let y = -dx * self.sin + dy * self.cos;
        [self.anchor[0] + x / self.scale, self.anchor[1] + y / self.scale]
    }
    /// View rotation in degrees (paper-space CCW positive).
    pub(crate) fn rotation_deg(self) -> f64 { self.sin.atan2(self.cos).to_degrees() }
}
fn view_transforms(page: &Page, views: &[ViewObject]) -> Vec<ViewTransform> {
    let fallback = [page.size_mm[0] * 0.5, page.size_mm[1] * 0.5];
    views.iter().enumerate().map(|(index, view)| {
        let anchor = page.view_anchors.get(index).copied().unwrap_or(fallback);
        let scale = if view.scale.is_finite() && view.scale > 0. { view.scale } else { 1. };
        let rotation = if view.rotation_deg.is_finite() { view.rotation_deg } else { 0. };
        let (sin, cos) = rotation.to_radians().sin_cos();
        let offset = if view.position_mm.iter().all(|v| v.is_finite()) { view.position_mm } else { [0., 0.] };
        ViewTransform { anchor, offset, scale, cos, sin }
    }).collect()
}
fn xml_escape(text: &str) -> String {
    text.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;").replace('\'', "&apos;")
}

#[derive(Clone, Default)]
pub(crate) struct Page {
    pub(crate) size_mm: [f64; 2],
    pub(crate) scale_label: String,
    pub(crate) annotation_summary: String,
    pub(crate) labels: Vec<PageLabel>,
    pub(crate) svg: String,
    /// HLR backend that produced this page ("Haecceity" / "OCCT" / "—").
    pub(crate) backend: String,
    /// View captions shown in the engineering-drawing structure tree.
    pub(crate) views: Vec<String>,
    /// Base paper-space anchor (cell centre) per view, in the same order as `views`.
    pub(crate) view_anchors: Vec<[f64; 2]>,
    /// Base paper-space bounding box per view: `[min, max]`.
    pub(crate) view_bounds: Vec<[[f64; 2]; 2]>,
    current_view: Option<usize>,
    lines: Vec<PaperLine>,
    hatch_lines: Vec<PaperLine>,
}
#[derive(Clone)]
struct PaperLine {
    points: Vec<[f64; 2]>,
    width: f64,
    dash: Option<[f64; 2]>,
    source: Option<ProjectionSource>,
    view: Option<usize>,
}
impl Page {
    pub(crate) fn line(
        &mut self,
        points: Vec<[f64; 2]>,
        width: f64,
        dash: Option<[f64; 2]>,
        source: Option<ProjectionSource>,
    ) {
        if points.len() < 2
            || points.iter().flatten().any(|v| !v.is_finite())
            || !width.is_finite()
            || width <= 0.
        {
            return;
        }
        if let Some([d, g]) = dash {
            if !d.is_finite() || !g.is_finite() || d <= 0. || g <= 0. {
                return;
            }
        }
        self.lines.push(PaperLine {
            points,
            width,
            dash,
            source,
            view: self.current_view,
        });
    }
    /// Number of paper-space stroke polylines (excluding hatch fills).
    pub(crate) fn stroke_count(&self) -> usize { self.lines.len() }
    pub(crate) fn begin_view(&mut self, index: usize) {
        self.current_view = Some(index);
    }
    pub(crate) fn end_view(&mut self) {
        self.current_view = None;
    }
    /// Clip paper-space hatch strokes to the already certified section loops.
    /// Even-odd parity, including holes, matches the SVG fill rule.
    /// This is display styling, not section topology reconstruction.
    pub(crate) fn hatch(
        &mut self,
        rings: &[Vec<[f64; 2]>],
        spacing: f64,
        angle: f64,
        width: f64,
    ) -> Result<(), String> {
        if !spacing.is_finite()
            || spacing <= 0.
            || !angle.is_finite()
            || !width.is_finite()
            || width <= 0.
        {
            return Err("剖面线参数无效".into());
        }
        let t = angle.to_radians();
        let normal = [t.cos(), t.sin()];
        let axis = [-t.sin(), t.cos()];
        let dot = |p: [f64; 2], v: [f64; 2]| p[0] * v[0] + p[1] * v[1];
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for ring in rings {
            if ring.len() < 3 || ring.iter().flatten().any(|v| !v.is_finite()) {
                return Err("剖面线轮廓无效".into());
            }
            for &p in ring {
                let u = dot(p, normal);
                lo = lo.min(u);
                hi = hi.max(u);
            }
        }
        if rings.is_empty() {
            return Ok(());
        }
        let start = (lo / spacing).ceil();
        let end = (hi / spacing).floor();
        if !start.is_finite() || !end.is_finite() || end - start > 10000. {
            return Err("剖面线数量超限".into());
        }
        let mut lines = Vec::new();
        for k in (start as i64)..=(end as i64) {
            let u = k as f64 * spacing;
            let mut hits = Vec::new();
            for ring in rings {
                for i in 0..ring.len() {
                    let a = ring[i];
                    let b = ring[(i + 1) % ring.len()];
                    let x = dot(a, normal);
                    let y = dot(b, normal);
                    if (x <= u && u < y) || (y <= u && u < x) {
                        let f = (u - x) / (y - x);
                        hits.push(dot(a, axis) + f * (dot(b, axis) - dot(a, axis)));
                    }
                }
            }
            hits.sort_by(f64::total_cmp);
            if hits.len() % 2 != 0 {
                return Err("剖面线交点奇偶不一致".into());
            }
            for pair in hits.chunks_exact(2) {
                if pair[1] - pair[0] <= 1e-9 {
                    continue;
                }
                let p = |v: f64| [normal[0] * u + axis[0] * v, normal[1] * u + axis[1] * v];
                lines.push(PaperLine {
                    points: vec![p(pair[0]), p(pair[1])],
                    width,
                    dash: None,
                    source: None,
                    view: self.current_view,
                });
                if lines.len() > 200000 {
                    return Err("剖面线段数量超限".into());
                }
            }
        }
        self.hatch_lines.extend(lines);
        Ok(())
    }
    pub(crate) fn rectangle(&mut self, a: [f64; 2], b: [f64; 2], width: f64) {
        self.line(vec![a, [b[0], a[1]], b, [a[0], b[1]], a], width, None, None);
    }
    /// Export SVG with current per-view transforms injected into the stored
    /// metadata-rich SVG. Returns `None` when the stored SVG no longer matches
    /// the view objects (for example after appending an associated view).
    pub(crate) fn svg_with_views(&self, views: &[ViewObject]) -> Option<String> {
        if self.svg.is_empty() { return None; }
        let marker = "data-view-index=\"";
        if self.svg.matches(marker).count() != views.len() { return None; }
        if views.iter().all(ViewObject::is_identity) { return Some(self.svg.clone()); }
        let transforms = view_transforms(self, views);
        let height = self.size_mm[1];
        let mut out = String::with_capacity(self.svg.len() + 96 * views.len());
        let mut rest = self.svg.as_str();
        let mut applied = 0usize;
        while let Some(pos) = rest.find(marker) {
            let after = pos + marker.len();
            let quote = rest[after..].find('"')? + after;
            let index: usize = rest[after..quote].parse().ok()?;
            let tag_start = rest[..pos].rfind("<g ")?;
            let tag_end = rest[pos..].find('>')? + pos;
            let view = views.get(index)?;
            let transform = transforms.get(index)?;
            if view.is_identity() {
                out.push_str(&rest[..=tag_end]);
            } else {
                let ax = transform.anchor[0];
                let ay = height - transform.anchor[1];
                let dx = transform.offset[0];
                let dy = -transform.offset[1];
                out.push_str(&rest[..tag_start]);
                let _ = write!(out, "<g transform=\"translate({dx:.9} {dy:.9}) translate({ax:.9} {ay:.9}) rotate({:.9}) scale({:.9}) translate({:.9} {:.9})\"", -view.rotation_deg, transform.scale, -ax, -ay);
                out.push_str(&rest[tag_start + 2..=tag_end]);
                applied += 1;
            }
            rest = &rest[tag_end + 1..];
        }
        out.push_str(rest);
        if applied != views.iter().filter(|v| !v.is_identity()).count() { return None; }
        Some(out)
    }
    /// Re-render the paper snapshot (lines, hatch, labels) with view transforms.
    pub(crate) fn compose_svg(&self, views: &[ViewObject]) -> String {
        let [width, height] = self.size_mm;
        let transforms = view_transforms(self, views);
        let map = |p: [f64; 2], view: Option<usize>| -> [f64; 2] {
            let p = view.and_then(|i| transforms.get(i)).map_or(p, |t| t.apply(p));
            [p[0], height - p[1]]
        };
        let mut svg = format!(r#"<svg xmlns="http://www.w3.org/2000/svg" width="{width}mm" height="{height}mm" viewBox="0 0 {width} {height}"><rect width="100%" height="100%" fill="white"/>"#);
        for line in self.hatch_lines.iter().chain(&self.lines) {
            if line.points.len() < 2 { continue; }
            let mut path = String::new();
            for (i, &p) in line.points.iter().enumerate() {
                let [x, y] = map(p, line.view);
                let _ = write!(path, "{} {x:.9} {y:.9} ", if i == 0 { "M" } else { "L" });
            }
            let dash = line.dash.map(|[d, g]| format!(r#" stroke-dasharray="{d} {g}""#)).unwrap_or_default();
            let _ = write!(svg, r#"<path d="{}" fill="none" stroke="black" stroke-width="{}"{dash}/>"#, path.trim_end(), line.width);
        }
        for label in &self.labels {
            let [x, y] = map(label.position, label.view);
            let anchor = if label.centred { "middle" } else { "start" };
            let rotate = if label.rotation_deg.abs() > 0.01 { format!(r#" transform="rotate({} {x:.9} {y:.9})""#, label.rotation_deg) } else { String::new() };
            let _ = write!(svg, r#"<text x="{x:.9}" y="{y:.9}" text-anchor="{anchor}" font-size="3.5" font-family="sans-serif"{rotate}>{}</text>"#, xml_escape(&label.text));
        }
        svg.push_str("</svg>");
        svg
    }
    /// Paper-space primitives for PDF / DXF / PNG export. View transforms are
    /// applied to lines, labels and (optionally) manual annotations.
    pub(crate) fn export_primitives(&self, transforms: &[ViewTransform], text_h: f64, manual: &[ManualAnnotation]) -> SheetPrims {
        let mut prims = SheetPrims { size_mm: self.size_mm, lines: Vec::new(), texts: Vec::new() };
        let map = |p: [f64; 2], view: Option<usize>| -> [f64; 2] {
            view.and_then(|index| transforms.get(index)).map_or(p, |transform| transform.apply(p))
        };
        for line in self.hatch_lines.iter().chain(&self.lines) {
            if line.points.len() < 2 { continue; }
            prims.lines.push(PrimLine { points: line.points.iter().map(|&p| map(p, line.view)).collect(), width: line.width, dash: line.dash });
        }
        for label in &self.labels {
            if label.text.trim().is_empty() { continue; }
            let transform = label.view.and_then(|index| transforms.get(index)).copied();
            let rotation = label.rotation_deg - transform.map_or(0.0, |t| t.rotation_deg()) as f32;
            prims.texts.push(PrimText {
                position: map(label.position, label.view),
                text: label.text.clone(),
                height: text_h,
                anchor: if label.centred { TextAnchor::Center } else { TextAnchor::Start },
                rotation_deg: rotation,
            });
        }
        push_manual_primitives(&mut prims, manual, transforms, text_h);
        prims
    }
}

/// Append the vector primitives of manual annotations (mapped through their
/// owning view transform) to an export snapshot.
pub(crate) fn push_manual_primitives(prims: &mut SheetPrims, manual: &[ManualAnnotation], transforms: &[ViewTransform], text_h: f64) {
    for ann in manual {
        let transform = ann.view.and_then(|index| transforms.get(index)).copied();
        let map = |p: [f64; 2]| transform.map_or(p, |t| t.apply(p));
        let height = if ann.height > 0.0 { ann.height } else { text_h };
        let (lines, texts) = crate::drawing_manual::annotation_primitives(ann, height);
        for points in lines {
            prims.lines.push(PrimLine { points: points.into_iter().map(map).collect(), width: 0.25, dash: None });
        }
        for text in texts {
            let rotation = text.rotation_deg - transform.map_or(0.0, |t| t.rotation_deg()) as f32;
            prims.texts.push(PrimText {
                position: map(text.position),
                text: text.text,
                height: text.height,
                anchor: if text.centred { TextAnchor::Center } else { TextAnchor::Start },
                rotation_deg: rotation,
            });
        }
    }
}
/// Reject near-tied distinct source identities rather than guessing from draw order.
fn unique_pick(
    candidates: &[(ProjectionSource, f32)],
    radius: f32,
    tie: f32,
) -> Option<ProjectionSource> {
    let &(source, best) = candidates
        .iter()
        .filter(|(_, d)| d.is_finite() && *d < radius)
        .min_by(|a, b| a.1.total_cmp(&b.1))?;
    if candidates
        .iter()
        .any(|(other, d)| *other != source && d.is_finite() && *d < radius && *d - best <= tie)
    {
        return None;
    }
    Some(source)
}
#[derive(Clone)]
pub(crate) struct Sheet {
    pub(crate) id: u64,
    pub(crate) title: String,
    pub(crate) geometry: Option<cad_ir::GeometryId>,
    pub(crate) page: Page,
    pub(crate) zoom: f32,
    pub(crate) pan: Vec2,
    pub(crate) view_scale: f64,
    pub(crate) view_rotation_deg: f64,
    pub(crate) view_position_mm: [f64; 2],
    pub(crate) template_name: String,
    pub(crate) template_frame: bool,
    pub(crate) template_title_block: bool,
    pub(crate) paper: crate::drawing_sheet::Paper,
    pub(crate) landscape: bool,
    pub(crate) first_angle: bool,
    pub(crate) hidden: bool,
    pub(crate) centerlines: bool,
    pub(crate) annotations: bool,
    /// Annotation style captured when the sheet was generated.
    pub(crate) style: crate::drawing_sheet::AnnotationStyle,
    pub(crate) selection: Option<ProjectionSource>,
    pub(crate) feature_sources: Vec<ProjectionSource>,
    /// Per-view 2D objects (position / scale / rotation / association).
    pub(crate) views: Vec<ViewObject>,
    pub(crate) selected_view: Option<usize>,
    drag_view: Option<usize>,
    /// Manual annotations added on this sheet (Batch 3).
    pub(crate) manual: Vec<ManualAnnotation>,
    pub(crate) next_manual_id: u64,
    drag_manual: Option<(usize, ManualHandle)>,
    /// Selected manual annotation (index into `manual`) for handle editing.
    selected_manual: Option<usize>,
    /// Active placement tool: next click(s) on the sheet create the annotation.
    manual_tool: Option<ManualDraft>,
}

/// Which part of a manual annotation is being dragged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ManualHandle { Body, From, To }

/// Placement state for a manual annotation. `from` is stored in the owning
/// view's local coordinates once the first click landed.
#[derive(Clone, Debug)]
pub(crate) struct ManualDraft {
    pub(crate) kind: ManualKind,
    pub(crate) view: Option<usize>,
    pub(crate) from: Option<[f64; 2]>,
}
impl Sheet {
    /// Keep the view-object list in sync with the page's view captions.
    pub(crate) fn sync_views(&mut self) {
        while self.views.len() < self.page.views.len() {
            let index = self.views.len();
            let mut view = ViewObject::from_caption(&self.page.views[index]);
            // Legacy pages have no per-view anchors; distribute captions over the
            // page so they can still be selected and moved.
            if self.page.view_anchors.get(index).is_none() && !self.page.views.is_empty() {
                let cols = (self.page.views.len() as f64).sqrt().ceil().max(1.);
                let rows = (self.page.views.len() as f64 / cols).ceil().max(1.);
                let col = index % cols as usize;
                let row = index / cols as usize;
                let w = self.page.size_mm[0] / cols;
                let h = self.page.size_mm[1] / rows;
                view.position_mm = [0., 0.];
                self.page.view_anchors.push([(col as f64 + 0.5) * w, self.page.size_mm[1] - (row as f64 + 0.5) * h]);
                self.page.view_bounds.push([[col as f64 * w, self.page.size_mm[1] - (row as f64 + 1.) * h], [(col as f64 + 1.) * w, self.page.size_mm[1] - row as f64 * h]]);
            }
            self.views.push(view);
        }
        if let Some(index) = self.selected_view {
            if index >= self.views.len() { self.selected_view = None; }
        }
    }
    pub(crate) fn view_transforms(&self) -> Vec<ViewTransform> {
        view_transforms(&self.page, &self.views)
    }
    /// Current paper-space bounding box of a view after its transform.
    pub(crate) fn view_bounds_mm(&self, index: usize) -> Option<[[f64; 2]; 2]> {
        let base = *self.page.view_bounds.get(index)?;
        let view = self.views.get(index)?;
        if view.is_identity() { return Some(base); }
        let transform = self.view_transforms().get(index).copied()?;
        let corners = [base[0], [base[1][0], base[0][1]], base[1], [base[0][0], base[1][1]]];
        let mut min = [f64::INFINITY; 2];
        let mut max = [f64::NEG_INFINITY; 2];
        for corner in corners {
            let p = transform.apply(corner);
            for k in 0..2 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        }
        Some([min, max])
    }
    pub(crate) fn view_contains(&self, index: usize, p: [f64; 2]) -> bool {
        let Some(bounds) = self.page.view_bounds.get(index) else {
            return self.page.view_anchors.get(index).is_some_and(|anchor| (p[0] - anchor[0]).hypot(p[1] - anchor[1]) <= 20.);
        };
        let transforms = self.view_transforms();
        let Some(transform) = transforms.get(index).copied() else { return false; };
        let q = transform.inverse(p);
        q[0] >= bounds[0][0] && q[0] <= bounds[1][0] && q[1] >= bounds[0][1] && q[1] <= bounds[1][1]
    }
    /// Align a view to its parent (or the first view / page centre).
    pub(crate) fn align_view(&mut self, index: usize, align: ViewAlign) -> bool {
        let Some(selected) = self.view_bounds_mm(index) else { return false; };
        let target_index = self.views.get(index).and_then(|view| view.parent)
            .filter(|parent| *parent != index && *parent < self.views.len())
            .or_else(|| if self.views.len() > 1 && index != 0 { Some(0) } else { None });
        let target = match target_index.and_then(|i| self.view_bounds_mm(i)) {
            Some(bounds) => bounds,
            None => [[0., 0.], [self.page.size_mm[0], self.page.size_mm[1]]],
        };
        let selected_center = [(selected[0][0] + selected[1][0]) * 0.5, (selected[0][1] + selected[1][1]) * 0.5];
        let target_center = [(target[0][0] + target[1][0]) * 0.5, (target[0][1] + target[1][1]) * 0.5];
        let delta = match align {
            ViewAlign::Left => [target[0][0] - selected[0][0], 0.],
            ViewAlign::Right => [target[1][0] - selected[1][0], 0.],
            ViewAlign::Top => [0., target[1][1] - selected[1][1]],
            ViewAlign::Bottom => [0., target[0][1] - selected[0][1]],
            ViewAlign::CenterX => [target_center[0] - selected_center[0], 0.],
            ViewAlign::CenterY => [0., target_center[1] - selected_center[1]],
        };
        if let Some(view) = self.views.get_mut(index) {
            view.position_mm[0] += delta[0];
            view.position_mm[1] += delta[1];
            true
        } else {
            false
        }
    }
    pub(crate) fn reset_view(&mut self, index: usize) -> bool {
        if let Some(view) = self.views.get_mut(index) {
            view.position_mm = [0., 0.];
            view.scale = 1.;
            view.rotation_deg = 0.;
            true
        } else {
            false
        }
    }
    pub(crate) fn composed_svg(&self) -> String {
        let transforms = self.view_transforms();
        let mut prims = SheetPrims { size_mm: self.page.size_mm, lines: Vec::new(), texts: Vec::new() };
        push_manual_primitives(&mut prims, &self.manual, &transforms, 3.5);
        if prims.lines.is_empty() && prims.texts.is_empty() {
            return self.page.svg_with_views(&self.views).unwrap_or_else(|| self.page.compose_svg(&self.views));
        }
        let group = crate::drawing_export::prims_to_svg_group(&prims, self.page.size_mm[1]);
        let mut svg = self.page.compose_svg(&self.views);
        if let Some(pos) = svg.rfind("</svg>") { svg.insert_str(pos, &group); }
        svg
    }
    /// Export snapshot (lines, texts, manual annotations) with view transforms.
    pub(crate) fn export_primitives(&self) -> SheetPrims {
        self.page.export_primitives(&self.view_transforms(), 3.5, &self.manual)
    }
    /// Add a manual annotation to the selected (or given) view at its anchor.
    pub(crate) fn add_manual(&mut self, kind: ManualKind, view: Option<usize>, text: Option<String>) -> usize {
        let view = view.or(self.selected_view).filter(|index| *index < self.views.len());
        let anchor = view.and_then(|index| self.page.view_anchors.get(index).copied())
            .unwrap_or([self.page.size_mm[0] * 0.5, self.page.size_mm[1] * 0.5]);
        let (from, to) = match kind {
            ManualKind::Linear => ([anchor[0] - 20., anchor[1] - 18.], [anchor[0] + 20., anchor[1] - 18.]),
            ManualKind::Leader => ([anchor[0] + 8., anchor[1] + 6.], [anchor[0] + 30., anchor[1] + 18.]),
            ManualKind::Datum => ([anchor[0] + 10., anchor[1] + 2.], [anchor[0] + 10., anchor[1] + 2.]),
            ManualKind::Tolerance => ([anchor[0] - 15., anchor[1] + 12.], [anchor[0] - 15., anchor[1] + 12.]),
            ManualKind::Roughness => ([anchor[0] - 25., anchor[1] + 5.], [anchor[0] - 25., anchor[1] + 5.]),
            ManualKind::Balloon => ([anchor[0] + 22., anchor[1] + 14.], [anchor[0] + 22., anchor[1] + 14.]),
            ManualKind::Note => ([anchor[0] - 30., anchor[1] - 22.], [anchor[0] - 30., anchor[1] - 22.]),
        };
        self.next_manual_id += 1;
        let id = self.next_manual_id;
        self.manual.push(ManualAnnotation {
            id, kind, view, from, to,
            text: text.unwrap_or_else(|| kind.default_text().to_owned()),
            height: 3.5,
        });
        let index = self.manual.len() - 1;
        self.selected_manual = Some(index);
        index
    }
    /// Start placement mode: the next click(s) on the drawing sheet place the
    /// annotation at the clicked position (two clicks for linear/leader).
    pub(crate) fn begin_manual(&mut self, kind: ManualKind) {
        self.selected_view = self.selected_view.filter(|index| *index < self.views.len());
        self.manual_tool = Some(ManualDraft { kind, view: None, from: None });
        self.drag_manual = None;
    }
    pub(crate) fn cancel_manual_tool(&mut self) {
        self.manual_tool = None;
    }
    /// Create a manual annotation at view-local coordinates picked on the sheet.
    pub(crate) fn create_manual(&mut self, kind: ManualKind, view: Option<usize>, from: [f64; 2], to: [f64; 2]) -> usize {
        let to = if kind.is_two_point() && (to[0] - from[0]).hypot(to[1] - from[1]) < 1.5 {
            [from[0] + 15.0, from[1]]
        } else {
            to
        };
        self.next_manual_id += 1;
        let id = self.next_manual_id;
        self.manual.push(ManualAnnotation { id, kind, view, from, to, text: kind.default_text().to_owned(), height: 3.5 });
        let index = self.manual.len() - 1;
        self.selected_manual = Some(index);
        self.manual_tool = None;
        index
    }
    /// Hit-test manual annotations in paper-space millimetres. Returns the
    /// annotation index and which handle/body was hit (top-most first).
    pub(crate) fn hit_manual(&self, paper_mm: [f64; 2], transforms: &[ViewTransform]) -> Option<(usize, ManualHandle)> {
        for (index, ann) in self.manual.iter().enumerate().rev() {
            let transform = ann.view.and_then(|view| transforms.get(view)).copied();
            let local = transform.map_or(paper_mm, |t| t.inverse(paper_mm));
            let scale = transform.map_or(1.0, |t| t.scale).max(1e-6);
            let tol = 5.0 / scale;
            if ann.kind.is_two_point() {
                if (local[0] - ann.to[0]).hypot(local[1] - ann.to[1]) <= tol { return Some((index, ManualHandle::To)); }
                if (local[0] - ann.from[0]).hypot(local[1] - ann.from[1]) <= tol { return Some((index, ManualHandle::From)); }
                let d = [ann.to[0] - ann.from[0], ann.to[1] - ann.from[1]];
                let len = d[0].hypot(d[1]);
                if len > 1e-6 {
                    let dir = [d[0] / len, d[1] / len];
                    let normal = [-dir[1], dir[0]];
                    let offset = ann.height * 2.6;
                    let a = [ann.from[0] + normal[0] * offset, ann.from[1] + normal[1] * offset];
                    let b = [ann.to[0] + normal[0] * offset, ann.to[1] + normal[1] * offset];
                    let segment_distance = |p: [f64; 2], s: [f64; 2], e: [f64; 2]| {
                        let ab = [e[0] - s[0], e[1] - s[1]];
                        let denom = ab[0] * ab[0] + ab[1] * ab[1];
                        let t = if denom > 1e-12 {
                            (((p[0] - s[0]) * ab[0] + (p[1] - s[1]) * ab[1]) / denom).clamp(0.0, 1.0)
                        } else { 0.0 };
                        (p[0] - (s[0] + ab[0] * t)).hypot(p[1] - (s[1] + ab[1] * t))
                    };
                    if segment_distance(local, a, b) <= tol || segment_distance(local, ann.from, ann.to) <= tol {
                        return Some((index, ManualHandle::Body));
                    }
                }
            } else {
                if (local[0] - ann.from[0]).hypot(local[1] - ann.from[1]) <= tol * 1.5 {
                    return Some((index, ManualHandle::Body));
                }
                let (lines, texts) = crate::drawing_manual::annotation_primitives(ann, ann.height);
                let mut min = ann.from;
                let mut max = ann.from;
                let mut include = |p: [f64; 2]| {
                    for k in 0..2 { min[k] = min[k].min(p[k]); max[k] = max[k].max(p[k]); }
                };
                for line in &lines { for p in line { include(*p); } }
                for text in &texts {
                    let w = crate::drawing_export::text_width_mm(&text.text, text.height);
                    include([text.position[0] - if text.centred { w * 0.5 } else { 0.0 }, text.position[1] - text.height * 0.5]);
                    include([text.position[0] + if text.centred { w * 0.5 } else { w }, text.position[1] + text.height * 0.5]);
                }
                let pad = tol * 0.6;
                if local[0] >= min[0] - pad && local[0] <= max[0] + pad
                    && local[1] >= min[1] - pad && local[1] <= max[1] + pad
                {
                    return Some((index, ManualHandle::Body));
                }
            }
        }
        None
    }
    /// Lint report for this sheet (review categories).
    pub(crate) fn review(&self) -> crate::drawing_review::ReviewReport {
        crate::drawing_review::review_sheet(&self.page, &self.sheet_options(), &self.title)
    }
    pub(crate) fn sheet_options(&self) -> crate::drawing_sheet::SheetOptions {
        let mut options = crate::drawing_sheet::SheetOptions::default();
        options.paper = self.paper;
        options.landscape = self.landscape;
        options.first_angle = self.first_angle;
        options.hidden = self.hidden;
        options.centerlines = self.centerlines;
        options.annotations = self.annotations;
        options.style = self.style.clone();
        options.template = self.template_name.clone();
        options.frame = self.template_frame;
        options.title_block = self.template_title_block;
        options.scale = crate::drawing_sheet::SheetScale::from_label(&self.page.scale_label).unwrap_or(crate::drawing_sheet::SheetScale::Auto);
        options
    }
}
/// Editable sheet state captured for undo/redo (everything a user can change
/// after generation; curves and SVG caches stay immutable).
#[derive(Clone, PartialEq)]
struct SheetEdit {
    id: u64,
    title: String,
    paper: crate::drawing_sheet::Paper,
    landscape: bool,
    first_angle: bool,
    hidden: bool,
    centerlines: bool,
    annotations: bool,
    style: crate::drawing_sheet::AnnotationStyle,
    template_name: String,
    template_frame: bool,
    template_title_block: bool,
    view_scale: f64,
    view_rotation_deg: f64,
    view_position_mm: [f64; 2],
    views: Vec<ViewObject>,
    manual: Vec<ManualAnnotation>,
    next_manual_id: u64,
    selected_view: Option<usize>,
}
#[derive(Clone, PartialEq)]
struct EditState { sheets: Vec<SheetEdit> }
#[derive(Clone)]
struct FullState { active: Option<u64>, next_id: u64, sheets: Vec<Sheet> }
#[derive(Clone)]
enum HistoryEntry { Edit(EditState), Full(FullState) }

#[derive(Default)]
pub(crate) struct Workspace {
    next_id: u64,
    sheets: Vec<Sheet>,
    pub(crate) active: Option<u64>,
    pub(crate) export_status: String,
    projection_request: Option<(usize, ProjectionSide)>,
    /// Horizontal scroll offset (pixels) of the bottom-left sheet tab strip.
    tab_scroll: f32,
    undo_stack: Vec<HistoryEntry>,
    redo_stack: Vec<HistoryEntry>,
    last_edit: Option<EditState>,
    /// Whether the floating manual-annotation palette is open over the viewport.
    pub(crate) manual_panel_open: bool,
}
impl Workspace {
    fn edit_state(&self) -> EditState {
        EditState { sheets: self.sheets.iter().map(|sheet| SheetEdit {
            id: sheet.id, title: sheet.title.clone(), paper: sheet.paper, landscape: sheet.landscape,
            first_angle: sheet.first_angle, hidden: sheet.hidden, centerlines: sheet.centerlines,
            annotations: sheet.annotations, style: sheet.style.clone(), template_name: sheet.template_name.clone(),
            template_frame: sheet.template_frame, template_title_block: sheet.template_title_block,
            view_scale: sheet.view_scale, view_rotation_deg: sheet.view_rotation_deg, view_position_mm: sheet.view_position_mm,
            views: sheet.views.clone(), manual: sheet.manual.clone(), next_manual_id: sheet.next_manual_id,
            selected_view: sheet.selected_view,
        }).collect() }
    }
    fn apply_edit_state(&mut self, state: &EditState) {
        for edit in &state.sheets {
            if let Some(sheet) = self.sheets.iter_mut().find(|sheet| sheet.id == edit.id) {
                sheet.title = edit.title.clone();
                sheet.paper = edit.paper;
                sheet.landscape = edit.landscape;
                sheet.first_angle = edit.first_angle;
                sheet.hidden = edit.hidden;
                sheet.centerlines = edit.centerlines;
                sheet.annotations = edit.annotations;
                sheet.style = edit.style.clone();
                sheet.template_name = edit.template_name.clone();
                sheet.template_frame = edit.template_frame;
                sheet.template_title_block = edit.template_title_block;
                sheet.view_scale = edit.view_scale;
                sheet.view_rotation_deg = edit.view_rotation_deg;
                sheet.view_position_mm = edit.view_position_mm;
                sheet.views = edit.views.clone();
                sheet.manual = edit.manual.clone();
                sheet.next_manual_id = edit.next_manual_id;
                sheet.selected_view = edit.selected_view;
                sheet.selected_manual = sheet.selected_manual.filter(|index| *index < sheet.manual.len());
                sheet.manual_tool = None;
            }
        }
    }
    fn full_state(&self) -> FullState {
        FullState { active: self.active, next_id: self.next_id, sheets: self.sheets.clone() }
    }
    fn restore_full(&mut self, state: FullState) {
        self.active = state.active;
        self.next_id = state.next_id;
        self.sheets = state.sheets;
        self.last_edit = None;
    }
    fn push_full_undo(&mut self) {
        self.undo_stack.push(HistoryEntry::Full(self.full_state()));
        if self.undo_stack.len() > 32 { self.undo_stack.remove(0); }
        self.redo_stack.clear();
        self.last_edit = None;
    }
    pub(crate) fn can_undo(&self) -> bool { !self.undo_stack.is_empty() }
    pub(crate) fn can_redo(&self) -> bool { !self.redo_stack.is_empty() }
    /// Undo the most recent edit (view/style/title/manual annotation) or
    /// structural change (sheet add/delete).
    pub(crate) fn undo(&mut self) -> bool {
        let Some(entry) = self.undo_stack.pop() else { return false; };
        match entry {
            HistoryEntry::Edit(state) => {
                let current = self.edit_state();
                self.apply_edit_state(&state);
                self.redo_stack.push(HistoryEntry::Edit(current));
                self.last_edit = Some(self.edit_state());
            }
            HistoryEntry::Full(state) => {
                let current = self.full_state();
                self.restore_full(state);
                self.redo_stack.push(HistoryEntry::Full(current));
            }
        }
        true
    }
    pub(crate) fn redo(&mut self) -> bool {
        let Some(entry) = self.redo_stack.pop() else { return false; };
        match entry {
            HistoryEntry::Edit(state) => {
                let current = self.edit_state();
                self.apply_edit_state(&state);
                self.undo_stack.push(HistoryEntry::Edit(current));
                self.last_edit = Some(self.edit_state());
            }
            HistoryEntry::Full(state) => {
                let current = self.full_state();
                self.restore_full(state);
                self.undo_stack.push(HistoryEntry::Full(current));
            }
        }
        true
    }
    /// Record an undo step whenever the editable state changed since the last
    /// frame (skipped while dragging so one drag is a single undo step).
    fn capture_edit_state(&mut self) {
        if self.active.is_none() { self.last_edit = None; return; }
        if self.sheets.iter().any(|sheet| sheet.drag_view.is_some() || sheet.drag_manual.is_some()) { return; }
        let current = self.edit_state();
        match &self.last_edit {
            None => self.last_edit = Some(current),
            Some(previous) if *previous != current => {
                self.undo_stack.push(HistoryEntry::Edit(previous.clone()));
                if self.undo_stack.len() > 64 { self.undo_stack.remove(0); }
                self.redo_stack.clear();
                self.last_edit = Some(current);
            }
            _ => {}
        }
    }
    pub(crate) fn add(&mut self, title: String, geometry: Option<cad_ir::GeometryId>, page: Page) {
        self.add_with_options(title, geometry, page, &crate::drawing_sheet::SheetOptions::default());
    }
    pub(crate) fn add_with_options(
        &mut self,
        title: String,
        geometry: Option<cad_ir::GeometryId>,
        page: Page,
        options: &crate::drawing_sheet::SheetOptions,
    ) {
        self.push_full_undo();
        self.next_id += 1;
        let id = self.next_id;
        let views: Vec<ViewObject> = page.views.iter().map(|caption| ViewObject::from_caption(caption)).collect();
        self.sheets.push(Sheet {
            id,
            title,
            geometry,
            page,
            zoom: 1.,
            pan: Vec2::ZERO,
            view_scale: 1.,
            view_rotation_deg: 0.,
            view_position_mm: [0., 0.],
            template_name: options.template.clone(),
            template_frame: options.frame,
            template_title_block: options.title_block,
            paper: options.paper,
            landscape: options.landscape,
            first_angle: options.first_angle,
            hidden: options.hidden,
            centerlines: options.centerlines,
            annotations: options.annotations,
            style: options.style.clone(),
            selection: None,
            feature_sources: Vec::new(),
            views,
            selected_view: None,
            drag_view: None,
            manual: Vec::new(),
            next_manual_id: 0,
            drag_manual: None,
            selected_manual: None,
            manual_tool: None,
        });
        self.active = Some(id);
        // Keep the newly created sheet visible: the strip clamps this to its
        // real maximum offset on the next frame.
        self.tab_scroll = 1.0e9;
    }
    /// Create an empty drawing sheet using the current page settings.
    pub(crate) fn add_blank(&mut self, options: &crate::drawing_sheet::SheetOptions) {
        let size = options.paper.dimensions(options.landscape);
        let page = Page {
            size_mm: size,
            scale_label: options.scale.label().to_owned(),
            backend: "—".into(),
            ..Default::default()
        };
        self.next_id += 1;
        let id = self.next_id;
        self.add_with_options(format!("图纸 {id}"), None, page, options);
    }
    pub(crate) fn is_empty(&self) -> bool {
        self.sheets.is_empty()
    }
    pub(crate) fn active_sheet_mut(&mut self) -> Option<&mut Sheet> {
        let id = self.active?;
        self.sheets.iter_mut().find(|sheet| sheet.id == id)
    }
    pub(crate) fn delete_active_sheet(&mut self) -> Option<u64> {
        let id = self.active?;
        if self.sheets.iter().any(|sheet| sheet.id == id) { self.push_full_undo(); }
        self.sheets.retain(|sheet| sheet.id != id);
        self.active = self.sheets.last().map(|sheet| sheet.id);
        Some(id)
    }
    pub(crate) fn export_active_sheet(&mut self) { self.export_active_format("svg"); }
    /// Export the active sheet in one of `svg`, `pdf`, `dxf` or `png`.
    pub(crate) fn export_active_format(&mut self, format: &str) {
        let status = (|| -> String {
            let Some(sheet) = self.sheets.iter().find(|sheet| Some(sheet.id) == self.active) else {
                return "没有可导出的当前图纸".into();
            };
            let (filter_name, ext) = match format {
                "pdf" => ("PDF", "pdf"),
                "dxf" => ("DXF", "dxf"),
                "png" => ("PNG", "png"),
                _ => ("SVG", "svg"),
            };
            let Some(path) = rfd::FileDialog::new()
                .add_filter(filter_name, &[ext])
                .set_file_name(&format!("sheet_{}.{ext}", sheet.id))
                .save_file()
            else { return String::new(); };
            let prims = sheet.export_primitives();
            let bytes: Vec<u8> = match format {
                "pdf" => crate::drawing_export::to_pdf(&prims),
                "dxf" => crate::drawing_export::to_dxf(&prims).into_bytes(),
                "png" => crate::drawing_export::to_png(&prims, 150.0),
                _ => sheet.composed_svg().into_bytes(),
            };
            match std::fs::write(&path, bytes) {
                Ok(()) => format!("Sheet {} 已导出 {}：{}", sheet.id, filter_name, path.display()),
                Err(e) => format!("导出失败：{e}"),
            }
        })();
        if !status.is_empty() { self.export_status = status; }
    }
    /// Batch export every sheet as SVG + PDF + DXF + PNG with a per-sheet
    /// review (lint) acceptance report (`review.txt` / `report.json`).
    pub(crate) fn export_all_sheets(&mut self) {
        if self.sheets.is_empty() {
            self.export_status = "工程图中还没有图纸".into();
            return;
        }
        let Some(dir) = rfd::FileDialog::new().pick_folder() else {
            return;
        };
        let mut exported = 0;
        let mut errors = Vec::new();
        let mut review_text = String::new();
        let mut report_sheets = Vec::new();
        let (mut incomplete, mut decision, mut readability, mut advisory) = (0usize, 0usize, 0usize, 0usize);
        for sheet in &self.sheets {
            let base = dir.join(format!("sheet_{:04}", sheet.id));
            let svg = sheet.composed_svg();
            // Never silently overwrite an existing drawing.
            match std::fs::OpenOptions::new()
                .write(true)
                .create_new(true)
                .open(base.with_extension("svg"))
                .and_then(|mut file| std::io::Write::write_all(&mut file, svg.as_bytes()))
            {
                Ok(()) => exported += 1,
                Err(e) => errors.push(format!("Sheet {} SVG: {e}", sheet.id)),
            }
            let prims = sheet.export_primitives();
            for (ext, bytes) in [
                ("pdf", crate::drawing_export::to_pdf(&prims)),
                ("dxf", crate::drawing_export::to_dxf(&prims).into_bytes()),
                ("png", crate::drawing_export::to_png(&prims, 120.0)),
            ] {
                if let Err(e) = std::fs::write(base.with_extension(ext), bytes) {
                    errors.push(format!("Sheet {} {}: {e}", sheet.id, ext.to_uppercase()));
                }
            }
            let review = sheet.review();
            incomplete += review.count(crate::drawing_review::ReviewSeverity::Incomplete);
            decision += review.count(crate::drawing_review::ReviewSeverity::Decision);
            readability += review.count(crate::drawing_review::ReviewSeverity::Readability);
            advisory += review.count(crate::drawing_review::ReviewSeverity::Advisory);
            review_text.push_str(&review.to_text(&format!("Sheet {} · {}", sheet.id, sheet.title)));
            review_text.push('\n');
            report_sheets.push(json!({"id": sheet.id, "title": sheet.title, "files": ["svg", "pdf", "dxf", "png"], "review": review.to_json()}));
        }
        let _ = std::fs::write(dir.join("review.txt"), &review_text);
        let report = json!({
            "schema": "drafton.batch-acceptance.v1",
            "sheets": report_sheets.len(),
            "review_counts": {"incomplete": incomplete, "decision": decision, "readability": readability, "advisory": advisory},
            "errors": errors,
            "items": report_sheets,
        });
        let _ = std::fs::write(dir.join("report.json"), serde_json::to_vec_pretty(&report).unwrap_or_default());
        self.export_status = format!(
            "已导出 {exported}/{} 张图纸（SVG/PDF/DXF/PNG + 验收报告）；检查：缺项 {incomplete} · 待决 {decision} · 可读性 {readability} · 建议 {advisory}；{}",
            self.sheets.len(),
            errors.join("; ")
        );
    }
    pub(crate) fn take_projection_request(&mut self) -> Option<(u64, usize, ProjectionSide)> {
        let (base, side) = self.projection_request.take()?;
        let id = self.active?;
        let sheet = self.sheets.iter().find(|sheet| sheet.id == id)?;
        (base < sheet.views.len()).then_some((id, base, side))
    }
    /// Active sheet id, selected view index and caption.
    pub(crate) fn selected_view_summary(&self) -> Option<(u64, usize, String)> {
        let id = self.active?;
        let sheet = self.sheets.iter().find(|sheet| sheet.id == id)?;
        let index = sheet.selected_view?;
        let view = sheet.views.get(index)?;
        Some((sheet.id, index, view.name.clone()))
    }
    pub(crate) fn align_selected_view(&mut self, align: ViewAlign) -> bool {
        let id = match self.active { Some(id) => id, None => return false };
        let Some(sheet) = self.sheets.iter_mut().find(|sheet| sheet.id == id) else { return false; };
        sheet.sync_views();
        let Some(index) = sheet.selected_view else { return false };
        sheet.align_view(index, align)
    }
    pub(crate) fn reset_selected_view(&mut self) -> bool {
        let id = match self.active { Some(id) => id, None => return false };
        let Some(sheet) = self.sheets.iter_mut().find(|sheet| sheet.id == id) else { return false; };
        sheet.sync_views();
        let Some(index) = sheet.selected_view else { return false };
        sheet.reset_view(index)
    }
    /// Look up the base view and sheet options for an associated projection.
    pub(crate) fn projection_base(&self, sheet_id: u64, base: usize) -> Option<(Option<cad_ir::GeometryId>, ViewObject, String, crate::drawing_sheet::SheetOptions)> {
        let sheet = self.sheets.iter().find(|sheet| sheet.id == sheet_id)?;
        let view = sheet.views.get(base)?.clone();
        Some((sheet.geometry, view, sheet.title.clone(), sheet.sheet_options()))
    }
    /// Merge a freshly projected single-view page into an existing sheet as an
    /// associated projection object aligned to its parent view.
    pub(crate) fn append_projection_view(
        &mut self,
        sheet_id: u64,
        base: usize,
        side: ProjectionSide,
        kind: ProjectionView,
        camera: Option<([f64; 3], [f64; 3])>,
        label: String,
        temp: Page,
    ) -> Result<usize, String> {
        let sheet = self.sheets.iter_mut().find(|sheet| sheet.id == sheet_id).ok_or("目标图纸已关闭")?;
        sheet.sync_views();
        if base >= sheet.views.len() { return Err("基础视图已不存在".into()); }
        let temp_anchor = temp.view_anchors.first().copied().ok_or("投影视图缺少锚点")?;
        let temp_bounds = temp.view_bounds.first().copied().ok_or("投影视图缺少范围")?;
        let base_bounds = sheet.view_bounds_mm(base).ok_or("基础视图缺少范围")?;
        let half_n = [(temp_bounds[1][0] - temp_bounds[0][0]) * 0.5, (temp_bounds[1][1] - temp_bounds[0][1]) * 0.5];
        let half_b = [(base_bounds[1][0] - base_bounds[0][0]) * 0.5, (base_bounds[1][1] - base_bounds[0][1]) * 0.5];
        let base_center = [(base_bounds[0][0] + base_bounds[1][0]) * 0.5, (base_bounds[0][1] + base_bounds[1][1]) * 0.5];
        let gap = 15.0;
        let offset = match side {
            ProjectionSide::Up => [0., half_b[1] + half_n[1] + gap],
            ProjectionSide::Down => [0., -(half_b[1] + half_n[1] + gap)],
            ProjectionSide::Left => [-(half_b[0] + half_n[0] + gap), 0.],
            ProjectionSide::Right => [half_b[0] + half_n[0] + gap, 0.],
        };
        let target = [base_center[0] + offset[0], base_center[1] + offset[1]];
        let delta = [target[0] - temp_anchor[0], target[1] - temp_anchor[1]];
        let new_index = sheet.views.len();
        let translated_bounds = [[temp_bounds[0][0] + delta[0], temp_bounds[0][1] + delta[1]], [temp_bounds[1][0] + delta[0], temp_bounds[1][1] + delta[1]]];
        for mut line in temp.lines {
            if line.view != Some(0) { continue; }
            for point in &mut line.points {
                point[0] += delta[0];
                point[1] += delta[1];
            }
            line.view = Some(new_index);
            sheet.page.lines.push(line);
        }
        for mut line in temp.hatch_lines {
            if line.view != Some(0) { continue; }
            for point in &mut line.points {
                point[0] += delta[0];
                point[1] += delta[1];
            }
            line.view = Some(new_index);
            sheet.page.hatch_lines.push(line);
        }
        for mut caption in temp.labels {
            if caption.view != Some(0) { continue; }
            if caption.centred && caption.text == label {
                caption.position = [target[0], translated_bounds[0][1] - 5.];
            } else {
                caption.position[0] += delta[0];
                caption.position[1] += delta[1];
            }
            caption.view = Some(new_index);
            sheet.page.labels.push(caption);
        }
        sheet.page.views.push(label.clone());
        sheet.page.view_anchors.push(target);
        sheet.page.view_bounds.push(translated_bounds);
        sheet.views.push(ViewObject {
            name: label,
            kind,
            position_mm: [0., 0.],
            scale: 1.,
            rotation_deg: 0.,
            parent: Some(base),
            axis: Some(side.axis()),
            camera,
        });
        sheet.selected_view = Some(new_index);
        Ok(new_index)
    }
    /// Left-hand engineering-drawing structure tree (sheet -> views).
    pub(crate) fn tree_panel(&mut self, ui: &mut egui::Ui) {
        ui.set_min_width(0.0);
        ui.spacing_mut().item_spacing = Vec2::new(4.0, 3.0);
        ui.spacing_mut().indent = 12.0;
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("工程图结构树").strong().size(13.0));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(egui::RichText::new(format!("{} 张图纸", self.sheets.len())).weak().size(10.0));
            });
        });
        ui.separator();
        let mut select: Option<Option<u64>> = None;
        let mut select_view: Option<(u64, usize)> = None;
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            if ui.selectable_label(self.active.is_none(), "▸ 三维模型").clicked() {
                select = Some(None);
            }
            for sheet in &self.sheets {
                let active = self.active == Some(sheet.id);
                let label = format!("▾ Sheet {} · {}", sheet.id, sheet.title);
                if ui.selectable_label(active, label).clicked() {
                    select = Some(Some(sheet.id));
                }
                if active {
                    ui.indent(("sheet_views", sheet.id), |ui| {
                        if sheet.views.is_empty() {
                            ui.label(egui::RichText::new("（空图纸）").weak().size(11.0));
                        }
                        for (index, view) in sheet.views.iter().enumerate() {
                            let caption = if let Some(parent) = view.parent {
                                format!("▸ {}（投影自视图 {}）", view.name, parent + 1)
                            } else {
                                format!("▸ {}", view.name)
                            };
                            if ui.selectable_label(sheet.selected_view == Some(index), caption).clicked() {
                                select_view = Some((sheet.id, index));
                            }
                        }
                        if !sheet.page.annotation_summary.is_empty() {
                            ui.label(egui::RichText::new(format!("标注：{}", sheet.page.annotation_summary)).weak().size(10.0));
                        }
                    });
                }
            }
        });
        if let Some(selection) = select {
            self.active = selection;
        }
        if let Some((sheet_id, index)) = select_view {
            self.active = Some(sheet_id);
            if let Some(sheet) = self.sheets.iter_mut().find(|sheet| sheet.id == sheet_id) {
                sheet.selected_view = Some(index);
            }
        }
    }
    /// Right-hand sheet properties panel (paper, scale, projection, display).
    pub(crate) fn properties_panel(&mut self, ui: &mut egui::Ui, status: &mut String) {
        ui.set_min_width(0.0);
        ui.spacing_mut().item_spacing = Vec2::new(4.0, 5.0);
        ui.label(egui::RichText::new("图纸属性").strong().size(13.0));
        ui.separator();
        let Some(sheet) = self.active_sheet_mut() else {
            ui.label(egui::RichText::new("当前未选择图纸").weak());
            return;
        };
        sheet.sync_views();
        let mut remove = false;
        let mut export_active = false;
        let mut align_command: Option<ViewAlign> = None;
        let mut reset_view = false;
        let mut open_manual_panel = false;
        egui::Grid::new("sheet_property_grid").num_columns(2).spacing([6.0, 5.0]).show(ui, |ui| {
            ui.label("名称");
            ui.text_edit_singleline(&mut sheet.title);
            ui.end_row();
            ui.label("图幅");
            let mut paper = sheet.paper;
            egui::ComboBox::from_id_salt("sheet_paper_property")
                .selected_text(paper.label())
                .width(120.0)
                .show_ui(ui, |ui| {
                    for option in crate::drawing_sheet::Paper::ALL {
                        ui.selectable_value(&mut paper, option, option.label());
                    }
                });
            if paper != sheet.paper {
                sheet.paper = paper;
                sheet.page.size_mm = paper.dimensions(sheet.landscape);
            }
            ui.end_row();
            ui.label("方向");
            if ui.checkbox(&mut sheet.landscape, "横向").changed() {
                sheet.page.size_mm = sheet.paper.dimensions(sheet.landscape);
            }
            ui.end_row();
            ui.label("比例");
            ui.label(if sheet.page.scale_label.is_empty() { "—" } else { &sheet.page.scale_label });
            ui.end_row();
            ui.label("投影法");
            egui::ComboBox::from_id_salt("sheet_projection_property")
                .selected_text(if sheet.first_angle { "第一角法" } else { "第三角法" })
                .width(120.0)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut sheet.first_angle, true, "第一角法");
                    ui.selectable_value(&mut sheet.first_angle, false, "第三角法");
                });
            ui.end_row();
            ui.label("隐藏线");
            ui.checkbox(&mut sheet.hidden, "显示");
            ui.end_row();
            ui.label("中心线");
            ui.checkbox(&mut sheet.centerlines, "显示");
            ui.end_row();
            ui.label("自动标注");
            ui.checkbox(&mut sheet.annotations, "启用");
            ui.end_row();
            ui.label("投影引擎");
            ui.label(if sheet.page.backend.is_empty() || sheet.page.backend == "—" { "—" } else { &sheet.page.backend });
            ui.end_row();
            ui.label("整页比例");
            ui.add(egui::DragValue::new(&mut sheet.view_scale).speed(0.05).range(0.01..=100.0));
            ui.end_row();
            ui.label("整页旋转°");
            ui.add(egui::DragValue::new(&mut sheet.view_rotation_deg).speed(1.0).range(-360.0..=360.0));
            ui.end_row();
            ui.label("整页偏移 mm");
            ui.horizontal(|ui| {
                ui.add(egui::DragValue::new(&mut sheet.view_position_mm[0]).speed(1.0));
                ui.add(egui::DragValue::new(&mut sheet.view_position_mm[1]).speed(1.0));
            });
            ui.end_row();
            ui.label("模板");
            ui.text_edit_singleline(&mut sheet.template_name);
            ui.end_row();
        });
        ui.horizontal(|ui| {
            ui.checkbox(&mut sheet.template_frame, "图框");
            ui.checkbox(&mut sheet.template_title_block, "标题栏");
        });
        if !sheet.page.annotation_summary.is_empty() {
            ui.label(egui::RichText::new(&sheet.page.annotation_summary).weak().size(10.5));
        }
        ui.separator();
        ui.label(egui::RichText::new("视图对象").strong().size(12.0));
        if sheet.views.is_empty() {
            ui.label(egui::RichText::new("当前图纸没有视图").weak().size(11.0));
        } else {
            let mut clicked_view: Option<usize> = None;
            ui.horizontal_wrapped(|ui| {
                for (index, view) in sheet.views.iter().enumerate() {
                    if ui.selectable_label(sheet.selected_view == Some(index), format!("{}. {}", index + 1, view.name)).clicked() {
                        clicked_view = Some(index);
                    }
                }
            });
            if let Some(index) = clicked_view {
                sheet.selected_view = Some(index);
            }
            if let Some(index) = sheet.selected_view {
                if let Some(view) = sheet.views.get_mut(index) {
                    ui.horizontal(|ui| {
                        ui.label("名称");
                        ui.text_edit_singleline(&mut view.name);
                    });
                    ui.horizontal(|ui| {
                        ui.label("比例");
                        ui.add(egui::DragValue::new(&mut view.scale).speed(0.05).range(0.05..=20.0));
                        ui.label("旋转°");
                        ui.add(egui::DragValue::new(&mut view.rotation_deg).speed(1.0).range(-360.0..=360.0));
                    });
                    ui.horizontal(|ui| {
                        ui.label("偏移 X/Y mm");
                        ui.add(egui::DragValue::new(&mut view.position_mm[0]).speed(0.5));
                        ui.add(egui::DragValue::new(&mut view.position_mm[1]).speed(0.5));
                    });
                    if let Some(parent) = view.parent {
                        ui.label(egui::RichText::new(format!("关联投影：父视图 {}", parent + 1)).weak().size(10.5));
                    }
                    if let Some(axis) = view.axis {
                        ui.label(egui::RichText::new(if axis[0] != 0. { "拖动约束：水平方向对齐父视图" } else { "拖动约束：垂直方向对齐父视图" }).weak().size(10.5));
                    }
                }
                ui.label(egui::RichText::new("对齐（相对父视图 / 首视图 / 图纸中心）").weak().size(10.5));
                ui.horizontal_wrapped(|ui| {
                    for align in ViewAlign::ALL {
                        if ui.small_button(align.label()).clicked() {
                            align_command = Some(align);
                        }
                    }
                });
                if ui.button("重置选中视图").clicked() {
                    reset_view = true;
                }
            }
        }
        if let Some(align) = align_command {
            if let Some(index) = sheet.selected_view {
                if sheet.align_view(index, align) {
                    *status = format!("视图已{}", align.label());
                }
            }
        }
        if reset_view {
            if let Some(index) = sheet.selected_view {
                if sheet.reset_view(index) {
                    *status = "选中视图参数已重置".into();
                }
            }
        }
        ui.separator();
        ui.label(egui::RichText::new("手动标注").strong().size(12.0));
        ui.horizontal(|ui| {
            if ui.button("打开手动标注面板").on_hover_text("在中心视口弹窗中放置、编辑和调整标注").clicked() {
                open_manual_panel = true;
            }
            ui.label(egui::RichText::new(format!("共 {} 项", sheet.manual.len())).weak().size(10.5));
        });
        if let Some(tool) = &sheet.manual_tool {
            ui.label(egui::RichText::new(format!("正在放置{}：在图纸上点击确定位置（Esc 取消）", tool.kind.label()))
                .color(Color32::from_rgb(120, 170, 230)).size(10.5));
        } else if let Some(index) = sheet.selected_manual.filter(|index| *index < sheet.manual.len()) {
            let ann = &sheet.manual[index];
            ui.label(egui::RichText::new(format!("已选：{} · {}", ann.kind.label(), ann.text)).weak().size(10.5));
        } else if !sheet.manual.is_empty() {
            ui.label(egui::RichText::new("在图纸上点击标注即可选中，拖动端点手柄调整长度/方向。").weak().size(10.5));
        }
        ui.separator();
        let report = sheet.review();
        ui.horizontal(|ui| {
            ui.label(egui::RichText::new("图纸检查").strong().size(12.0));
            ui.label(egui::RichText::new(report.summary_line()).weak().size(10.0));
        });
        if report.findings.is_empty() {
            ui.label(egui::RichText::new("未发现问题").weak().size(10.5));
        } else {
            egui::ScrollArea::vertical().max_height(150.0).id_salt("sheet_review_findings").show(ui, |ui| {
                for finding in &report.findings {
                    ui.horizontal_wrapped(|ui| {
                        ui.colored_label(finding.severity.color(), format!("[{}]", finding.severity.label()));
                        ui.label(egui::RichText::new(format!("{}：{}", finding.rule, finding.message)).size(10.5));
                    });
                }
            });
        }
        ui.separator();
        ui.horizontal(|ui| {
            if ui.button("适应图纸").clicked() {
                sheet.zoom = 1.;
                sheet.pan = Vec2::ZERO;
            }
            if ui.button("恢复视图参数").clicked() {
                sheet.view_scale = 1.;
                sheet.view_rotation_deg = 0.;
                sheet.view_position_mm = [0., 0.];
                for index in 0..sheet.views.len() {
                    sheet.reset_view(index);
                }
            }
        });
        ui.horizontal(|ui| {
            if ui.button("导出当前 Sheet").clicked() {
                export_active = true;
            }
            if ui.button("删除图纸").clicked() {
                remove = true;
            }
        });
        if export_active {
            self.export_active_sheet();
            *status = self.export_status.clone();
        }
        if remove {
            if let Some(id) = self.delete_active_sheet() {
                *status = format!("已删除 Sheet {id}");
            }
        }
        if open_manual_panel {
            self.manual_panel_open = true;
        }
    }
    /// Enter placement mode for a manual annotation kind on the active sheet.
    pub(crate) fn begin_manual(&mut self, kind: ManualKind) -> bool {
        let Some(sheet) = self.active_sheet_mut() else { return false; };
        sheet.sync_views();
        sheet.begin_manual(kind);
        true
    }
    /// Floating manual-annotation palette rendered over the central viewport.
    /// It owns tool selection, placement instructions, the selected-annotation
    /// editor (text / text height / coordinates) and the annotation list.
    pub(crate) fn manual_window(&mut self, ctx: &egui::Context) {
        if !self.manual_panel_open { return; }
        let Some(sheet) = self.active_sheet_mut() else {
            self.manual_panel_open = false;
            return;
        };
        sheet.sync_views();
        let mut open = true;
        let mut finish = false;
        let mut cancel_tool = false;
        egui::Window::new("手动标注")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .default_width(520.0)
            .anchor(egui::Align2::CENTER_TOP, [0.0, 96.0])
            .show(ctx, |ui| {
                ui.set_min_width(500.0);
                ui.spacing_mut().item_spacing = Vec2::new(6.0, 5.0);
                if let Some(tool) = sheet.manual_tool.clone() {
                    ui.horizontal_wrapped(|ui| {
                        let hint = if tool.kind.is_two_point() {
                            if tool.from.is_some() {
                                format!("放置{}：在图纸上点击第二个点（Esc 取消）", tool.kind.label())
                            } else {
                                format!("放置{}：在图纸上点击起点（Esc 取消）", tool.kind.label())
                            }
                        } else {
                            format!("放置{}：在图纸上点击放置位置（Esc 取消）", tool.kind.label())
                        };
                        ui.label(egui::RichText::new(hint).color(Color32::from_rgb(120, 170, 230)).size(11.0));
                        if ui.small_button("取消").clicked() { cancel_tool = true; }
                    });
                } else {
                    ui.label(egui::RichText::new("选择一种标注，然后在图纸上点击放置；选中后拖动端点手柄调整长度/方向，拖动主体移动。").weak().size(10.5));
                }
                ui.horizontal_wrapped(|ui| {
                    for kind in ManualKind::ALL {
                        let selected = sheet.manual_tool.as_ref().is_some_and(|tool| tool.kind == kind);
                        if ui.selectable_label(selected, format!("＋{}", kind.label())).on_hover_text("点击后在图纸上放置").clicked() {
                            sheet.begin_manual(kind);
                        }
                    }
                });
                ui.separator();
                if let Some(index) = sheet.selected_manual.filter(|index| *index < sheet.manual.len()) {
                    let ann = &mut sheet.manual[index];
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new(format!("已选标注 #{} · {}", ann.id, ann.kind.label())).strong().size(11.5));
                        ui.label("文字");
                        ui.add(egui::TextEdit::singleline(&mut ann.text).desired_width(150.0));
                        ui.label("字高");
                        ui.add(egui::DragValue::new(&mut ann.height).speed(0.1).range(1.5..=15.0).suffix(" mm"));
                    });
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new("起点 x/y").weak().size(10.0));
                        ui.add(egui::DragValue::new(&mut ann.from[0]).speed(0.5).prefix("x "));
                        ui.add(egui::DragValue::new(&mut ann.from[1]).speed(0.5).prefix("y "));
                        if ann.kind.is_two_point() {
                            ui.label(egui::RichText::new("终点 x/y").weak().size(10.0));
                            ui.add(egui::DragValue::new(&mut ann.to[0]).speed(0.5).prefix("x "));
                            ui.add(egui::DragValue::new(&mut ann.to[1]).speed(0.5).prefix("y "));
                        }
                        if ann.kind == ManualKind::Linear {
                            ui.label(egui::RichText::new(format!("测量 {:.2} mm", ann.measured_value())).weak().size(10.0));
                        }
                    });
                } else {
                    ui.label(egui::RichText::new("尚未选中标注：在图纸上点击一个标注，或在下方列表中选择。").weak().size(10.5));
                }
                ui.separator();
                let mut select_index: Option<usize> = None;
                let mut remove_index: Option<usize> = None;
                if sheet.manual.is_empty() {
                    ui.label(egui::RichText::new("当前图纸还没有手动标注。").weak().size(10.5));
                } else {
                    egui::ScrollArea::vertical().max_height(150.0).id_salt("manual_window_list").show(ui, |ui| {
                        for (index, ann) in sheet.manual.iter().enumerate() {
                            ui.horizontal(|ui| {
                                let selected = sheet.selected_manual == Some(index);
                                let summary = if ann.text.trim().is_empty() { "（自动测量值）".to_string() } else { ann.text.clone() };
                                if ui.selectable_label(selected, format!("{}. {} · {}", index + 1, ann.kind.label(), summary)).clicked() {
                                    select_index = Some(index);
                                }
                                if ui.small_button("×").on_hover_text("删除该标注").clicked() {
                                    remove_index = Some(index);
                                }
                            });
                        }
                    });
                }
                if let Some(index) = select_index {
                    sheet.selected_manual = Some(index);
                }
                if let Some(index) = remove_index {
                    if index < sheet.manual.len() {
                        sheet.manual.remove(index);
                        sheet.selected_manual = None;
                    }
                }
                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button("完成").clicked() { finish = true; }
                    ui.label(egui::RichText::new("Esc 取消放置；Delete 删除选中标注；改动可用 Ctrl+Z 撤销。").weak().size(10.0));
                });
                if cancel_tool {
                    sheet.manual_tool = None;
                }
            });
        if let Some(sheet) = self.active_sheet_mut() {
            if finish || cancel_tool { sheet.manual_tool = None; }
        }
        if !open || finish {
            self.manual_panel_open = false;
        }
    }
    fn source_json(source: Option<ProjectionSource>) -> Value {
        match source {
            Some(ProjectionSource::Face(id)) => json!({"kind":"face","id":id.0}),
            Some(ProjectionSource::Edge(id)) => json!({"kind":"edge","id":id.0}),
            None => Value::Null,
        }
    }
    fn source_value(value: &Value) -> Result<Option<ProjectionSource>, String> {
        if value.is_null() {
            return Ok(None);
        };
        let id = value
            .get("id")
            .and_then(Value::as_u64)
            .ok_or("工程图来源 ID 无效")?;
        match value.get("kind").and_then(Value::as_str) {
            Some("face") => Ok(Some(ProjectionSource::Face(cad_ir::topology::TopologyId(
                id,
            )))),
            Some("edge") => Ok(Some(ProjectionSource::Edge(cad_ir::topology::TopologyId(
                id,
            )))),
            _ => Err("工程图来源类型无效".into()),
        }
    }
    fn line_json(line: &PaperLine) -> Value {
        json!({"points":line.points,"width":line.width,"dash":line.dash,"source":Self::source_json(line.source),"view":line.view})
    }
    fn line_value(value: &Value) -> Result<PaperLine, String> {
        let points: Vec<[f64; 2]> =
            serde_json::from_value(value.get("points").cloned().ok_or("工程图线段缺少点列")?)
                .map_err(|e| format!("工程图线段点列无效：{e}"))?;
        if points.len() < 2 || points.iter().flatten().any(|v| !v.is_finite()) {
            return Err("工程图线段点列无效".into());
        }
        let width = value
            .get("width")
            .and_then(Value::as_f64)
            .ok_or("工程图线宽无效")?;
        if !width.is_finite() || width <= 0. {
            return Err("工程图线宽无效".into());
        }
        let dash: Option<[f64; 2]> =
            serde_json::from_value(value.get("dash").cloned().unwrap_or(Value::Null))
                .map_err(|e| format!("工程图虚线参数无效：{e}"))?;
        if dash.is_some_and(|d| !d.iter().all(|v| v.is_finite() && *v > 0.)) {
            return Err("工程图虚线参数无效".into());
        }
        Ok(PaperLine {
            points,
            width,
            dash,
            source: Self::source_value(value.get("source").unwrap_or(&Value::Null))?,
            view: value.get("view").and_then(Value::as_u64).map(|index| index as usize),
        })
    }
    fn label_json(label: &PageLabel) -> Value {
        json!({"position":label.position,"text":label.text,"centred":label.centred,"view":label.view,"rotation_deg":label.rotation_deg})
    }
    fn labels_value(value: &Value) -> Result<Vec<PageLabel>, String> {
        let Some(items) = value.as_array() else { return Err("工程图文字标注无效".into()); };
        let mut labels = Vec::with_capacity(items.len());
        for item in items {
            if let Some(row) = item.as_array() {
                // Legacy tuple form: [position, text, centred].
                let position: [f64; 2] = serde_json::from_value(row.first().cloned().ok_or("工程图文字标注缺少位置")?)
                    .map_err(|e| format!("工程图文字标注位置无效：{e}"))?;
                let text = row.get(1).and_then(Value::as_str).ok_or("工程图文字标注缺少文字")?.to_owned();
                let centred = row.get(2).and_then(Value::as_bool).unwrap_or(false);
                if !position.iter().all(|v| v.is_finite()) { return Err("工程图文字标注位置无效".into()); }
                labels.push(PageLabel { position, text, centred, view: None, rotation_deg: 0.0 });
            } else if item.is_object() {
                let position: [f64; 2] = serde_json::from_value(item.get("position").cloned().ok_or("工程图文字标注缺少位置")?)
                    .map_err(|e| format!("工程图文字标注位置无效：{e}"))?;
                if !position.iter().all(|v| v.is_finite()) { return Err("工程图文字标注位置无效".into()); }
                labels.push(PageLabel {
                    position,
                    text: item.get("text").and_then(Value::as_str).unwrap_or("").to_owned(),
                    centred: item.get("centred").and_then(Value::as_bool).unwrap_or(false),
                    view: item.get("view").and_then(Value::as_u64).map(|index| index as usize),
                    rotation_deg: item.get("rotation_deg").and_then(Value::as_f64).filter(|v| v.is_finite()).unwrap_or(0.0) as f32,
                });
            } else {
                return Err("工程图文字标注格式无效".into());
            }
        }
        Ok(labels)
    }
    fn manual_value(value: &Value) -> Vec<ManualAnnotation> {
        let mut items: Vec<ManualAnnotation> = value.as_array().map(|rows| rows.iter().filter_map(ManualAnnotation::from_json).collect()).unwrap_or_default();
        items.sort_by_key(|item| item.id);
        items
    }
    fn view_json(view: &ViewObject) -> Value {
        json!({
            "name": view.name, "kind": view.kind.label(), "position_mm": view.position_mm,
            "scale": view.scale, "rotation_deg": view.rotation_deg, "parent": view.parent,
            "axis": view.axis, "camera": view.camera,
        })
    }
    fn views_value(value: &Value, captions: &[String]) -> Vec<ViewObject> {
        let mut views: Vec<ViewObject> = captions.iter().map(|caption| ViewObject::from_caption(caption)).collect();
        if let Some(items) = value.as_array() {
            for (index, item) in items.iter().enumerate() {
                let Some(view) = views.get_mut(index) else { break };
                let Some(label) = item.get("kind").and_then(Value::as_str) else { continue };
                let kind = ProjectionView::from_label(label).unwrap_or(ProjectionView::Custom);
                if let Some(name) = item.get("name").and_then(Value::as_str) { view.name = name.to_owned(); }
                view.kind = kind;
                if let Ok(position) = serde_json::from_value::<[f64; 2]>(item.get("position_mm").cloned().unwrap_or(Value::Null)) {
                    if position.iter().all(|v| v.is_finite()) { view.position_mm = position; }
                }
                if let Some(scale) = item.get("scale").and_then(Value::as_f64) {
                    if scale.is_finite() && scale > 0. { view.scale = scale; }
                }
                if let Some(rotation) = item.get("rotation_deg").and_then(Value::as_f64) {
                    if rotation.is_finite() { view.rotation_deg = rotation; }
                }
                view.parent = item.get("parent").and_then(Value::as_u64).map(|index| index as usize);
                view.axis = serde_json::from_value(item.get("axis").cloned().unwrap_or(Value::Null)).ok();
                view.camera = serde_json::from_value(item.get("camera").cloned().unwrap_or(Value::Null)).ok();
            }
        }
        views
    }
    pub(crate) fn save_document(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("Drafton 工程图文档", &["drafton.json", "json"])
            .set_file_name("DraftonDrawing.drafton.json")
            .save_file()
        else {
            return;
        };
        let sheets=self.sheets.iter().map(|sheet|json!({
            "id":sheet.id,"title":sheet.title,"geometry":sheet.geometry.map(|id|id.0),
            "size_mm":sheet.page.size_mm,"scale_label":sheet.page.scale_label,
            "annotation_summary":sheet.page.annotation_summary,
            "labels":sheet.page.labels.iter().map(Self::label_json).collect::<Vec<_>>(),
            "svg":sheet.page.svg,"backend":sheet.page.backend,"views":sheet.page.views,
            "view_anchors":sheet.page.view_anchors,"view_bounds":sheet.page.view_bounds,
            "views_meta":sheet.views.iter().map(Self::view_json).collect::<Vec<_>>(),
            "selected_view":sheet.selected_view,
            "lines":sheet.page.lines.iter().map(Self::line_json).collect::<Vec<_>>(),
            "hatch_lines":sheet.page.hatch_lines.iter().map(Self::line_json).collect::<Vec<_>>(),
            "zoom":sheet.zoom,"pan":[sheet.pan.x,sheet.pan.y],
            "view_scale":sheet.view_scale,"view_rotation_deg":sheet.view_rotation_deg,"view_position_mm":sheet.view_position_mm,
            "template_name":sheet.template_name,"template_frame":sheet.template_frame,"template_title_block":sheet.template_title_block,
            "paper":sheet.paper.label(),"landscape":sheet.landscape,"first_angle":sheet.first_angle,"hidden":sheet.hidden,
            "centerlines":sheet.centerlines,"annotations":sheet.annotations,
            "style":sheet.style.to_json(),
            "manual":sheet.manual.iter().map(ManualAnnotation::to_json).collect::<Vec<_>>(),
            "next_manual_id":sheet.next_manual_id,
        })).collect::<Vec<_>>();
        let workspace_value = json!({"schema":"drafton.drawing.v1","active":self.active,"next_id":self.next_id,"sheets":sheets});
        let value = match DrawingDocument::from_workspace_value(&workspace_value) {
            Ok(value) => value,
            Err(error) => {
                self.export_status = format!("工程图文档模型转换失败：{error}");
                return;
            }
        };
        self.export_status = match serde_json::to_vec_pretty(&value) {
            Ok(bytes) => match std::fs::write(&path, bytes) {
                Ok(()) => format!("工程图文档已保存：{}", path.display()),
                Err(e) => format!("工程图文档保存失败：{e}"),
            },
            Err(e) => format!("工程图文档序列化失败：{e}"),
        };
    }
    pub(crate) fn load_document(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("Drafton 工程图文档", &["json"])
            .pick_file()
        else {
            return;
        };
        let result = (|| -> Result<Workspace, String> {
            let value: Value =
                serde_json::from_slice(&std::fs::read(&path).map_err(|e| e.to_string())?)
                    .map_err(|e| format!("工程图 JSON 无效：{e}"))?;
            let value = if value.get("schema").and_then(Value::as_str) == Some(crate::drawing_document::SCHEMA) {
                DrawingDocument::to_workspace_value(&value)?
            } else { value };
            if value.get("schema").and_then(Value::as_str) != Some("drafton.drawing.v1") { return Err("工程图文档版本不受支持".into()); }
            let mut workspace = Workspace {
                next_id: value.get("next_id").and_then(Value::as_u64).unwrap_or(0),
                sheets: Vec::new(),
                active: value.get("active").and_then(Value::as_u64),
                export_status: String::new(),
                projection_request: None,
                tab_scroll: 0.0,
                ..Default::default()
            };
            let raw_sheets = value
                .get("sheets")
                .and_then(Value::as_array)
                .ok_or("工程图文档缺少 Sheet")?;
            let mut ids = std::collections::HashSet::new();
            for raw in raw_sheets {
                let id = raw
                    .get("id")
                    .and_then(Value::as_u64)
                    .ok_or("Sheet ID 无效")?;
                if id == 0 || !ids.insert(id) {
                    return Err("Sheet ID 重复或无效".into());
                }
                let size: [f64; 2] =
                    serde_json::from_value(raw.get("size_mm").cloned().ok_or("Sheet 图幅缺失")?)
                        .map_err(|e| e.to_string())?;
                if !size.iter().all(|v| v.is_finite() && *v > 0.) {
                    return Err("Sheet 图幅无效".into());
                }
                let mut page = Page {
                    size_mm: size,
                    annotation_summary: raw.get("annotation_summary").and_then(Value::as_str).unwrap_or("").to_owned(),
                    scale_label: raw
                        .get("scale_label")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_owned(),
                    labels: Self::labels_value(raw.get("labels").unwrap_or(&Value::Null))?,
                    svg: raw
                        .get("svg")
                        .and_then(Value::as_str)
                        .unwrap_or("")
                        .to_owned(),
                    backend: raw.get("backend").and_then(Value::as_str).unwrap_or("").to_owned(),
                    views: raw.get("views").and_then(Value::as_array).map(|views| views.iter().filter_map(|view| view.as_str().map(str::to_owned)).collect()).unwrap_or_default(),
                    view_anchors: serde_json::from_value(raw.get("view_anchors").cloned().unwrap_or(json!([])))
                        .map_err(|e| format!("视图锚点无效：{e}"))?,
                    view_bounds: serde_json::from_value(raw.get("view_bounds").cloned().unwrap_or(json!([])))
                        .map_err(|e| format!("视图范围无效：{e}"))?,
                    current_view: None,
                    lines: Vec::new(),
                    hatch_lines: Vec::new(),
                };
                for line in raw
                    .get("lines")
                    .and_then(Value::as_array)
                    .ok_or("Sheet 曲线缺失")?
                {
                    page.lines.push(Self::line_value(line)?)
                }
                if let Some(hatch_lines) = raw.get("hatch_lines").and_then(Value::as_array) {
                    for line in hatch_lines {
                        page.hatch_lines.push(Self::line_value(line)?)
                    }
                }
                let zoom = raw.get("zoom").and_then(Value::as_f64).unwrap_or(1.) as f32;
                let pan: [f32; 2] =
                    serde_json::from_value(raw.get("pan").cloned().unwrap_or(json!([0., 0.])))
                        .map_err(|e| e.to_string())?;
                let view_scale = raw.get("view_scale").and_then(Value::as_f64).unwrap_or(1.);
                let view_rotation_deg = raw.get("view_rotation_deg").and_then(Value::as_f64).unwrap_or(0.);
                let view_position_mm: [f64; 2] = serde_json::from_value(raw.get("view_position_mm").cloned().unwrap_or(json!([0.,0.]))).map_err(|e| e.to_string())?;
                if !view_scale.is_finite() || view_scale <= 0. || !view_rotation_deg.is_finite() || !view_position_mm.iter().all(|v| v.is_finite()) { return Err("视图编辑参数无效".into()); }
                if !zoom.is_finite() || zoom <= 0. || !pan.iter().all(|v| v.is_finite()) {
                    return Err("Sheet 视口状态无效".into());
                }
                let views = Self::views_value(raw.get("views_meta").unwrap_or(&Value::Null), &page.views);
                let selected_view = raw.get("selected_view").and_then(Value::as_u64).map(|index| index as usize).filter(|index| *index < views.len());
                workspace.sheets.push(Sheet {
                    id,
                    title: raw
                        .get("title")
                        .and_then(Value::as_str)
                        .unwrap_or("Sheet")
                        .to_owned(),
                    geometry: raw
                        .get("geometry")
                        .and_then(Value::as_u64)
                        .map(cad_ir::GeometryId),
                    page,
                    zoom,
                    pan: Vec2::new(pan[0], pan[1]),
                    view_scale,
                    view_rotation_deg,
                    view_position_mm,
                    template_name: raw.get("template_name").and_then(Value::as_str).unwrap_or("Drafton default").to_owned(),
                    template_frame: raw.get("template_frame").and_then(Value::as_bool).unwrap_or(true),
                    template_title_block: raw.get("template_title_block").and_then(Value::as_bool).unwrap_or(true),
                    paper: raw.get("paper").and_then(Value::as_str).and_then(crate::drawing_sheet::Paper::from_label).unwrap_or(crate::drawing_sheet::Paper::A3),
                    landscape: raw.get("landscape").and_then(Value::as_bool).unwrap_or(size[0] >= size[1]),
                    first_angle: raw.get("first_angle").and_then(Value::as_bool).unwrap_or(true),
                    hidden: raw.get("hidden").and_then(Value::as_bool).unwrap_or(true),
                    centerlines: raw.get("centerlines").and_then(Value::as_bool).unwrap_or(true),
                    annotations: raw.get("annotations").and_then(Value::as_bool).unwrap_or(true),
                    style: crate::drawing_sheet::AnnotationStyle::from_json(raw.get("style").unwrap_or(&Value::Null)),
                    selection: None,
                    feature_sources: Vec::new(),
                    views,
                    selected_view,
                    drag_view: None,
                    manual: Self::manual_value(raw.get("manual").unwrap_or(&Value::Null)),
                    next_manual_id: raw.get("next_manual_id").and_then(Value::as_u64).unwrap_or(0),
                    drag_manual: None,
                    selected_manual: None,
                    manual_tool: None,
                });
                workspace.next_id = workspace.next_id.max(id);
            }
            if workspace.active.is_some_and(|id| !ids.contains(&id)) {
                workspace.active = workspace.sheets.last().map(|s| s.id);
            }
            Ok(workspace)
        })();
        match result {
            Ok(mut loaded) => {
                loaded.export_status =
                    format!("工程图文档已打开：{}；三维来源需重新核验", path.display());
                *self = loaded;
            }
            Err(e) => self.export_status = format!("工程图文档打开失败：{e}"),
        }
    }
    /// Bottom-left sheet tab strip: `三维模型 | Sheet 1 · title | ... | ＋`.
    /// Tabs are laid out left to right; when they overflow, the ◀ / ▶ buttons
    /// (or mouse wheel) scroll the strip so later sheets stay reachable.
    pub(crate) fn sheet_tabs(&mut self, ui: &mut egui::Ui, options: &crate::drawing_sheet::SheetOptions) {
        let mut select: Option<Option<u64>> = None;
        let mut add_page = false;
        let mut scroll_step: f32 = 0.0;
        ui.horizontal_centered(|ui| {
            ui.spacing_mut().item_spacing = Vec2::new(4.0, 2.0);
            if ui.selectable_label(self.active.is_none(), "三维模型").on_hover_text("查看三维模型视口").clicked() {
                select = Some(None);
            }
            ui.separator();
            if ui.add_enabled(self.tab_scroll > 0.5, egui::Button::new("◀").small())
                .on_hover_text("向左滚动 Sheet 标签").clicked()
            {
                scroll_step = -180.0;
            }
            let strip_width = (ui.available_width() - 46.0).max(120.0);
            let offset = (self.tab_scroll + scroll_step).max(0.0);
            let output = egui::ScrollArea::horizontal()
                .id_salt("sheet_tab_strip")
                .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
                .auto_shrink([false, true])
                .max_width(strip_width)
                .horizontal_scroll_offset(offset)
                .show(ui, |ui| {
                    ui.horizontal_centered(|ui| {
                        ui.spacing_mut().item_spacing = Vec2::new(4.0, 2.0);
                        for sheet in &self.sheets {
                            let text = if sheet.title.is_empty() {
                                format!("Sheet {}", sheet.id)
                            } else {
                                format!("Sheet {} · {}", sheet.id, sheet.title)
                            };
                            if ui.selectable_label(self.active == Some(sheet.id), text).clicked() {
                                select = Some(Some(sheet.id));
                            }
                        }
                        if ui.button("＋").on_hover_text("添加图页").clicked() {
                            add_page = true;
                        }
                    });
                });
            self.tab_scroll = output.state.clamped_offset().x;
            if ui.button("▶").on_hover_text("向右排列 / 滚动 Sheet 标签").clicked() {
                scroll_step = 180.0;
            }
            if scroll_step != 0.0 {
                self.tab_scroll = (self.tab_scroll + scroll_step).max(0.0);
            }
            if !self.export_status.is_empty() {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.add(egui::Label::new(egui::RichText::new(&self.export_status).weak().size(10.5)).truncate());
                });
            }
        });
        if let Some(selection) = select {
            self.active = selection;
        }
        if add_page {
            self.add_blank(options);
        }
    }
    /// Find an existing page only by definition and typed source identity.
    /// Prefer the currently active page, otherwise stable creation order.
    pub(crate) fn locate_source(
        &mut self,
        geometry: cad_ir::GeometryId,
        source: ProjectionSource,
    ) -> bool {
        let matches = |sheet: &Sheet| {
            sheet.geometry == Some(geometry)
                && sheet
                    .page
                    .lines
                    .iter()
                    .any(|line| line.source == Some(source))
        };
        let index = self
            .sheets
            .iter()
            .position(|s| Some(s.id) == self.active && matches(s))
            .or_else(|| self.sheets.iter().position(matches));
        let Some(index) = index else { return false };
        let sheet = &mut self.sheets[index];
        sheet.selection = Some(source);
        sheet.feature_sources.clear();
        self.active = Some(sheet.id);
        true
    }
    /// Highlight only directly attributable projection sources from an existing feature.
    /// Prefer the page with the greatest number of distinct matching sources.
    pub(crate) fn locate_feature_sources(
        &mut self,
        geometry: cad_ir::GeometryId,
        sources: &[ProjectionSource],
    ) -> usize {
        let mut best = None;
        let mut best_count = 0;
        for (index, sheet) in self.sheets.iter().enumerate() {
            if sheet.geometry != Some(geometry) {
                continue;
            }
            let mut matched = Vec::new();
            for line in &sheet.page.lines {
                if let Some(source) = line.source {
                    if sources.contains(&source) && !matched.contains(&source) {
                        matched.push(source);
                    }
                }
            }
            let count = matched.len();
            if count > best_count
                || (count > 0 && count == best_count && self.active == Some(sheet.id))
            {
                best = Some((index, matched));
                best_count = count;
            }
        }
        let Some((index, matched)) = best else {
            return 0;
        };
        let sheet = &mut self.sheets[index];
        sheet.selection = None;
        sheet.feature_sources = matched;
        self.active = Some(sheet.id);
        best_count
    }
    pub(crate) fn selected_source(&self) -> Option<(cad_ir::GeometryId, ProjectionSource)> {
        let sheet = self.sheets.iter().find(|s| Some(s.id) == self.active)?;
        Some((sheet.geometry?, sheet.selection?))
    }
    pub(crate) fn reset_active_view(&mut self) -> bool {
        let Some(sheet) = self.sheets.iter_mut().find(|sheet| Some(sheet.id) == self.active) else {
            return false;
        };
        sheet.view_scale = 1.;
        sheet.view_rotation_deg = 0.;
        sheet.view_position_mm = [0., 0.];
        sheet.zoom = 1.;
        sheet.pan = Vec2::ZERO;
        for index in 0..sheet.views.len() {
            sheet.reset_view(index);
        }
        true
    }
    pub(crate) fn draw(&mut self, ui: &mut egui::Ui) {
        let Some(id) = self.active else { return };
        let Some(sheet) = self.sheets.iter_mut().find(|s| s.id == id) else {
            self.active = None;
            return;
        };
        sheet.sync_views();
        // Repair invalid sheet/viewport state instead of leaving a blank gray canvas.
        if !sheet.page.size_mm.iter().all(|v| v.is_finite() && *v > 0.) {
            sheet.page.size_mm = sheet.paper.dimensions(sheet.landscape);
        }
        if !sheet.zoom.is_finite() || sheet.zoom <= 0. { sheet.zoom = 1.; }
        if !sheet.pan.x.is_finite() || !sheet.pan.y.is_finite() { sheet.pan = Vec2::ZERO; }
        if !sheet.view_scale.is_finite() || sheet.view_scale <= 0. { sheet.view_scale = 1.; }
        if !sheet.view_rotation_deg.is_finite() { sheet.view_rotation_deg = 0.; }
        if sheet.view_position_mm.iter().any(|v| !v.is_finite()) { sheet.view_position_mm = [0., 0.]; }
        if sheet.selected_manual.is_some_and(|index| index >= sheet.manual.len()) { sheet.selected_manual = None; }
        let escape_pressed = ui.input(|i| i.key_pressed(egui::Key::Escape));
        let delete_pressed = ui.input(|i| i.key_pressed(egui::Key::Delete) || i.key_pressed(egui::Key::Backspace));
        if escape_pressed {
            sheet.manual_tool = None;
            sheet.drag_manual = None;
        }
        if delete_pressed && sheet.manual_tool.is_none() {
            if let Some(index) = sheet.selected_manual.filter(|index| *index < sheet.manual.len()) {
                sheet.manual.remove(index);
                sheet.selected_manual = None;
            }
        }
        let mut projection_request: Option<(usize, ProjectionSide)> = None;
        let (rect, response) = ui.allocate_exact_size(
            ui.available_size().max(Vec2::splat(1.)),
            Sense::click_and_drag(),
        );
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 0., Color32::from_gray(105));
        let size = Vec2::new(sheet.page.size_mm[0] as f32, sheet.page.size_mm[1] as f32);
        if !size.x.is_finite() || !size.y.is_finite() || size.x <= 0. || size.y <= 0. {
            return;
        }
        let fit = (rect.width() / size.x).min(rect.height() / size.y) * 0.94;
        if !fit.is_finite() || fit <= 0. {
            return;
        }
        if response.double_clicked() {
            sheet.zoom = 1.;
            sheet.pan = Vec2::ZERO;
        }
        if response.hovered() {
            let scroll = ui.input(|i| i.smooth_scroll_delta.y);
            if scroll != 0. {
                let old = sheet.zoom;
                sheet.zoom = (old * (scroll * 0.002).exp()).clamp(0.1, 100.);
                if let Some(mouse) = response.hover_pos() {
                    let offset = mouse - rect.center() - sheet.pan;
                    sheet.pan += offset * (1. - sheet.zoom / old);
                }
            }
        }
        let scale = fit * sheet.zoom * sheet.view_scale as f32;
        let origin = rect.center()
            + sheet.pan
            + Vec2::new(
                sheet.view_position_mm[0] as f32,
                -sheet.view_position_mm[1] as f32,
            ) * fit
            - size * scale * 0.5;
        let paper_center = [sheet.page.size_mm[0] * 0.5, sheet.page.size_mm[1] * 0.5];
        let angle = (sheet.view_rotation_deg as f32).to_radians();
        let (sin, cos) = angle.sin_cos();
        let screen_center = origin + size * scale * 0.5;
        let to_screen = |p: [f64; 2]| -> Pos2 {
            let x = (p[0] - paper_center[0]) as f32;
            let y = (p[1] - paper_center[1]) as f32;
            screen_center + Vec2::new(x * cos - y * sin, x * sin + y * cos) * scale
        };
        let to_paper = |screen: Pos2| -> [f64; 2] {
            let local = (screen - screen_center) / scale.max(1e-9);
            let x = local.x * cos + local.y * sin;
            let y = -local.x * sin + local.y * cos;
            [paper_center[0] + x as f64, paper_center[1] + y as f64]
        };
        let paper = egui::Rect::from_min_size(origin, size * scale);
        painter.rect_filled(paper, 0., Color32::WHITE);
        if sheet.template_frame {
            let frame = Stroke::new((0.25 * scale).max(0.6), Color32::DARK_GRAY);
            painter.line_segment([paper.left_top(), paper.right_top()], frame);
            painter.line_segment([paper.right_top(), paper.right_bottom()], frame);
            painter.line_segment([paper.right_bottom(), paper.left_bottom()], frame);
            painter.line_segment([paper.left_bottom(), paper.left_top()], frame);
        }
        if sheet.template_title_block {
            let width = (paper.width() * 0.28).max(80.);
            let height = (paper.height() * 0.08).max(28.);
            let block = egui::Rect::from_min_max(
                egui::pos2(paper.right() - width, paper.bottom() - height),
                paper.right_bottom(),
            );
            let stroke = Stroke::new((0.2 * scale).max(0.5), Color32::DARK_GRAY);
            painter.line_segment([block.left_top(), block.right_top()], stroke);
            painter.line_segment([block.right_top(), block.right_bottom()], stroke);
            painter.line_segment([block.right_bottom(), block.left_bottom()], stroke);
            painter.line_segment([block.left_bottom(), block.left_top()], stroke);
            painter.text(
                block.center(),
                egui::Align2::CENTER_CENTER,
                &sheet.template_name,
                egui::FontId::proportional((3.0 * scale).clamp(4.0, 360.0).round()),
                Color32::DARK_GRAY,
            );
        }
        let pointer = response.interact_pointer_pos();
        let view_at = |sheet: &Sheet, screen: Pos2| -> Option<usize> {
            if !paper.contains(screen) { return None; }
            let mm = to_paper(screen);
            (0..sheet.views.len()).rev().find(|&index| sheet.view_contains(index, mm))
        };
        let mut handle_hit: Option<ProjectionSide> = None;
        let mut handle_centers: Vec<(ProjectionSide, Pos2)> = Vec::new();
        if let Some(selected) = sheet.selected_view {
            if let Some(bounds) = sheet.view_bounds_mm(selected) {
                let corners = [
                    to_screen([bounds[0][0], bounds[0][1]]),
                    to_screen([bounds[1][0], bounds[0][1]]),
                    to_screen([bounds[1][0], bounds[1][1]]),
                    to_screen([bounds[0][0], bounds[1][1]]),
                ];
                let min_x = corners.iter().map(|p| p.x).fold(f32::INFINITY, f32::min);
                let max_x = corners.iter().map(|p| p.x).fold(f32::NEG_INFINITY, f32::max);
                let min_y = corners.iter().map(|p| p.y).fold(f32::INFINITY, f32::min);
                let max_y = corners.iter().map(|p| p.y).fold(f32::NEG_INFINITY, f32::max);
                let cx = (min_x + max_x) * 0.5;
                let cy = (min_y + max_y) * 0.5;
                handle_centers = vec![
                    (ProjectionSide::Up, egui::pos2(cx, min_y - 14.)),
                    (ProjectionSide::Down, egui::pos2(cx, max_y + 14.)),
                    (ProjectionSide::Left, egui::pos2(min_x - 14., cy)),
                    (ProjectionSide::Right, egui::pos2(max_x + 14., cy)),
                ];
                if let Some(p) = pointer {
                    if let Some((side, _)) = handle_centers.iter().find(|(_, center)| p.distance(*center) <= 10.) {
                        handle_hit = Some(*side);
                    }
                }
            }
        }
        if response.drag_started() {
            let transforms_now = sheet.view_transforms();
            let manual_hit = if sheet.manual_tool.is_some() {
                None
            } else {
                pointer.filter(|p| paper.contains(*p))
                    .and_then(|screen| sheet.hit_manual(to_paper(screen), &transforms_now))
            };
            if let Some((index, handle)) = manual_hit {
                sheet.drag_manual = Some((index, handle));
                sheet.selected_manual = Some(index);
                sheet.drag_view = None;
            } else {
                sheet.drag_manual = None;
                if sheet.manual_tool.is_none() {
                    let started = pointer.and_then(|p| view_at(sheet, p));
                    sheet.drag_view = started;
                    if let Some(index) = started { sheet.selected_view = Some(index); }
                }
            }
        }
        if response.dragged() {
            let delta = ui.input(|i| i.pointer.delta());
            if let Some((index, handle)) = sheet.drag_manual {
                let transforms_now = sheet.view_transforms();
                let factor = (fit * sheet.zoom * sheet.view_scale as f32).max(1e-6) as f64;
                let paper_delta = [delta.x as f64 / factor, -(delta.y as f64) / factor];
                let view_transform = sheet.manual.get(index).and_then(|ann| ann.view).and_then(|view| transforms_now.get(view)).copied();
                let (lx, ly) = match view_transform {
                    Some(t) => (((paper_delta[0] * t.cos + paper_delta[1] * t.sin) / t.scale), ((-paper_delta[0] * t.sin + paper_delta[1] * t.cos) / t.scale)),
                    None => (paper_delta[0], paper_delta[1]),
                };
                if let Some(ann) = sheet.manual.get_mut(index) {
                    match handle {
                        ManualHandle::Body => {
                            ann.from[0] += lx; ann.from[1] += ly;
                            ann.to[0] += lx; ann.to[1] += ly;
                        }
                        ManualHandle::From => { ann.from[0] += lx; ann.from[1] += ly; }
                        ManualHandle::To => { ann.to[0] += lx; ann.to[1] += ly; }
                    }
                }
            } else if let Some(index) = sheet.drag_view {
                let factor = (fit * sheet.zoom * sheet.view_scale as f32).max(1e-6) as f64;
                let mut mm = [delta.x as f64 / factor, -(delta.y as f64) / factor];
                if let Some(view) = sheet.views.get_mut(index) {
                    if let Some(axis) = view.axis {
                        let along = mm[0] * axis[0] + mm[1] * axis[1];
                        mm = [axis[0] * along, axis[1] * along];
                    }
                    view.position_mm[0] += mm[0];
                    view.position_mm[1] += mm[1];
                }
            } else {
                sheet.pan += delta;
            }
        }
        if response.drag_stopped() {
            sheet.drag_view = None;
            sheet.drag_manual = None;
        }
        if response.clicked() && !response.double_clicked() {
            let transforms_now = sheet.view_transforms();
            if let Some(tool) = sheet.manual_tool.clone() {
                // Placement mode: clicks on the paper pick the anchor / end point
                // instead of selecting views or projection sources.
                if let Some(screen) = pointer.filter(|p| paper.contains(*p)) {
                    let mm = to_paper(screen);
                    let view = if tool.kind.is_two_point() && tool.from.is_some() {
                        tool.view
                    } else {
                        tool.view.or_else(|| view_at(sheet, screen))
                    };
                    let transform = view.and_then(|index| transforms_now.get(index)).copied();
                    let local = transform.map_or(mm, |t| t.inverse(mm));
                    if tool.kind.is_two_point() {
                        if tool.from.is_none() {
                            if let Some(draft) = sheet.manual_tool.as_mut() {
                                draft.from = Some(local);
                                draft.view = view;
                            }
                        } else if let Some(from) = tool.from {
                            sheet.create_manual(tool.kind, view, from, local);
                            sheet.selected_view = None;
                        }
                    } else {
                        sheet.create_manual(tool.kind, view, local, local);
                        sheet.selected_view = None;
                    }
                }
            } else if let Some(side) = handle_hit {
                if let Some(selected) = sheet.selected_view {
                    projection_request = Some((selected, side));
                }
            } else {
                let manual_selected = pointer.filter(|p| paper.contains(*p))
                    .and_then(|screen| sheet.hit_manual(to_paper(screen), &transforms_now))
                    .map(|(index, _)| index);
                sheet.selected_manual = manual_selected;
                if manual_selected.is_some() {
                    // Keep the view selection intact but skip picking geometry.
                } else {
                sheet.selected_view = pointer.and_then(|p| view_at(sheet, p));
                sheet.selection = None;
                sheet.feature_sources.clear();
                if let Some(mouse) = pointer.filter(|p| paper.contains(*p)) {
                    let transforms = sheet.view_transforms();
                    let mut candidates = Vec::new();
                    for line in &sheet.page.lines {
                        let Some(source) = line.source else { continue };
                        let transform = line.view.and_then(|index| transforms.get(index)).copied();
                        for pair in line.points.windows(2) {
                            let a = to_screen(transform.map_or(pair[0], |t| t.apply(pair[0])));
                            let b = to_screen(transform.map_or(pair[1], |t| t.apply(pair[1])));
                            let ab = b - a;
                            let t = if ab.length_sq() > 0. {
                                ((mouse - a).dot(ab) / ab.length_sq()).clamp(0., 1.)
                            } else {
                                0.
                            };
                            let d = mouse.distance(a + ab * t);
                            if d < 6.0 {
                                candidates.push((source, d));
                            }
                        }
                    }
                    sheet.selection = unique_pick(&candidates, 6.0, 0.5);
                }
                }
            }
        }
        let transforms = sheet.view_transforms();
        let page_painter = painter.with_clip_rect(rect.intersect(paper));
        // Vector-crisp stroke widths: grow sub-linearly with zoom so lines and
        // pen-font dimension strokes stay hairline-sharp instead of fattening
        // like an upscaled bitmap, and never drop below a visible hairline.
        let zoom_boost = sheet.zoom.max(1.0).sqrt();
        let width_base = fit * sheet.view_scale as f32 * zoom_boost;
        for line in sheet.page.hatch_lines.iter().chain(&sheet.page.lines) {
            let selected = line.source.is_some_and(|source| {
                sheet.selection == Some(source) || sheet.feature_sources.contains(&source)
            });
            let stroke = Stroke::new(
                (line.width as f32 * width_base).clamp(0.45, 2.4),
                if selected {
                    Color32::from_rgb(0, 110, 220)
                } else {
                    Color32::BLACK
                },
            );
            let transform = line.view.and_then(|index| transforms.get(index)).copied();
            let points: Vec<Pos2> = line.points.iter().map(|&p| to_screen(transform.map_or(p, |t| t.apply(p)))).collect();
            if points.len() < 2 { continue; }
            if let Some([dash, gap]) = line.dash {
                // egui provides the existing dashed polyline renderer.
                page_painter.extend(egui::Shape::dashed_line(
                    &points,
                    stroke,
                    (dash as f32 * scale).max(0.5),
                    (gap as f32 * scale).max(0.5),
                ));
            } else {
                page_painter.add(egui::Shape::line(points, stroke));
            }
        }
        let label_font = egui::FontId::proportional((3.5 * scale).clamp(4.0, 360.0).round());
        for label in &sheet.page.labels {
            let transform = label.view.and_then(|index| transforms.get(index)).copied();
            let position = to_screen(transform.map_or(label.position, |t| t.apply(label.position)));
            let align = if label.centred { egui::Align2::CENTER_CENTER } else { egui::Align2::LEFT_CENTER };
            if label.rotation_deg.abs() > 0.01 {
                // Rotated text (vertical dimension values): keep the anchor fixed
                // while rotating so glyphs stay centred on the dimension line.
                let galley = page_painter.layout_no_wrap(label.text.clone(), label_font.clone(), Color32::BLACK);
                let shape = egui::epaint::TextShape::new(position, galley, Color32::BLACK)
                    .with_angle_and_anchor(label.rotation_deg.to_radians(), align);
                page_painter.add(egui::Shape::Text(shape));
            } else {
                page_painter.text(position, align, &label.text, label_font.clone(), Color32::BLACK);
            }
        }
        let accent = Color32::from_rgb(0, 110, 220);
        for (ann_index, ann) in sheet.manual.iter().enumerate() {
            let transform = ann.view.and_then(|index| transforms.get(index)).copied();
            let map = |p: [f64; 2]| transform.map_or(p, |t| t.apply(p));
            let selected = sheet.selected_manual == Some(ann_index);
            let (lines, texts) = crate::drawing_manual::annotation_primitives(ann, ann.height);
            let ink = if selected { accent } else { Color32::BLACK };
            let stroke = Stroke::new((0.25 * width_base).clamp(0.5, 2.0), ink);
            for points in lines {
                let screen: Vec<Pos2> = points.into_iter().map(|p| to_screen(map(p))).collect();
                if screen.len() >= 2 { page_painter.add(egui::Shape::line(screen, stroke)); }
            }
            for text in texts {
                let position = to_screen(map(text.position));
                let font = egui::FontId::proportional((text.height as f32 * scale).clamp(4.0, 360.0).round());
                let rotation = text.rotation_deg - transform.map_or(0.0, |t| t.rotation_deg()) as f32;
                let align = if text.centred { egui::Align2::CENTER_CENTER } else { egui::Align2::LEFT_CENTER };
                if rotation.abs() > 0.01 {
                    let galley = page_painter.layout_no_wrap(text.text.clone(), font, ink);
                    let shape = egui::epaint::TextShape::new(position, galley, ink)
                        .with_angle_and_anchor(rotation.to_radians(), align);
                    page_painter.add(egui::Shape::Text(shape));
                } else {
                    page_painter.text(position, align, &text.text, font, ink);
                }
            }
        }
        // Selected annotation handles: drag From/To to resize or re-orient,
        // drag the body/dimension line to move the whole annotation.
        if let Some(index) = sheet.selected_manual.filter(|index| *index < sheet.manual.len()) {
            let ann = &sheet.manual[index];
            let transform = ann.view.and_then(|index| transforms.get(index)).copied();
            let map = |p: [f64; 2]| transform.map_or(p, |t| t.apply(p));
            if ann.kind.is_two_point() {
                let d = [ann.to[0] - ann.from[0], ann.to[1] - ann.from[1]];
                let len = d[0].hypot(d[1]);
                if len > 1e-6 {
                    let dir = [d[0] / len, d[1] / len];
                    let normal = [-dir[1], dir[0]];
                    let offset = ann.height * 2.6;
                    let a = to_screen(map([ann.from[0] + normal[0] * offset, ann.from[1] + normal[1] * offset]));
                    let b = to_screen(map([ann.to[0] + normal[0] * offset, ann.to[1] + normal[1] * offset]));
                    painter.line_segment([a, b], Stroke::new(3.0, accent.gamma_multiply(0.35)));
                }
            }
            let handles: Vec<[f64; 2]> = if ann.kind.is_two_point() { vec![ann.from, ann.to] } else { vec![ann.from] };
            for handle in handles {
                let p = to_screen(map(handle));
                let rect = egui::Rect::from_center_size(p, Vec2::splat(9.0));
                painter.rect_filled(rect, 1.5, accent);
                painter.rect_stroke(rect, 1.5, Stroke::new(1.0, Color32::WHITE), egui::StrokeKind::Outside);
            }
        }
        // Live preview of the annotation being placed (follows the cursor).
        if let Some(tool) = sheet.manual_tool.clone() {
            if let Some(mouse) = pointer.filter(|p| paper.contains(*p)) {
                let mm = to_paper(mouse);
                let view = if tool.kind.is_two_point() && tool.from.is_some() {
                    tool.view
                } else {
                    tool.view.or_else(|| view_at(sheet, mouse))
                };
                let transform = view.and_then(|index| transforms.get(index)).copied();
                let local = transform.map_or(mm, |t| t.inverse(mm));
                let preview_from = tool.from.unwrap_or(local);
                let preview = ManualAnnotation {
                    id: 0, kind: tool.kind, view,
                    from: preview_from, to: local,
                    text: tool.kind.default_text().to_owned(), height: 3.5,
                };
                let map = |p: [f64; 2]| transform.map_or(p, |t| t.apply(p));
                let (lines, texts) = crate::drawing_manual::annotation_primitives(&preview, preview.height);
                let ghost = Stroke::new(1.2, accent.gamma_multiply(0.8));
                for points in lines {
                    let screen: Vec<Pos2> = points.into_iter().map(|p| to_screen(map(p))).collect();
                    if screen.len() >= 2 { page_painter.add(egui::Shape::line(screen, ghost)); }
                }
                for text in texts {
                    let position = to_screen(map(text.position));
                    let font = egui::FontId::proportional((text.height as f32 * scale).clamp(4.0, 360.0).round());
                    let align = if text.centred { egui::Align2::CENTER_CENTER } else { egui::Align2::LEFT_CENTER };
                    page_painter.text(position, align, &text.text, font, accent.gamma_multiply(0.85));
                }
                if tool.kind.is_two_point() && tool.from.is_some() {
                    let a = to_screen(map(preview_from));
                    painter.line_segment([a, mouse], Stroke::new(1.0, accent.gamma_multiply(0.55)));
                }
                painter.circle_stroke(mouse, 5.0, Stroke::new(1.2, accent));
            }
        }
        if let Some(selected) = sheet.selected_view {
            if let Some(bounds) = sheet.view_bounds_mm(selected) {
                let corners = [
                    to_screen([bounds[0][0], bounds[0][1]]),
                    to_screen([bounds[1][0], bounds[0][1]]),
                    to_screen([bounds[1][0], bounds[1][1]]),
                    to_screen([bounds[0][0], bounds[1][1]]),
                ];
                let stroke = Stroke::new(1.4, Color32::from_rgb(0, 120, 220));
                for index in 0..4 {
                    painter.line_segment([corners[index], corners[(index + 1) % 4]], stroke);
                }
                for (side, center) in &handle_centers {
                    painter.circle_filled(*center, 8.0, Color32::from_rgb(0, 120, 220));
                    let arrow = match side {
                        ProjectionSide::Up => "↑",
                        ProjectionSide::Down => "↓",
                        ProjectionSide::Left => "←",
                        ProjectionSide::Right => "→",
                    };
                    painter.text(*center, egui::Align2::CENTER_CENTER, arrow, egui::FontId::proportional(10.0), Color32::WHITE);
                }
            }
        }
        self.projection_request = projection_request;
        self.capture_edit_state();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn hatch_preserves_holes_and_disjoint_sections() {
        let ring = |a: f64, b: f64, c: f64, d: f64| vec![[a, b], [c, b], [c, d], [a, d]];
        let mut page = Page::default();
        page.hatch(
            &[
                ring(0., 0., 10., 10.),
                ring(3., 3., 7., 7.),
                ring(0., 12., 10., 14.),
            ],
            2.,
            0.,
            0.2,
        )
        .unwrap();
        let spans: Vec<_> = page
            .hatch_lines
            .iter()
            .filter(|l| l.points[0][0] == 4.)
            .map(|l| [l.points[0][1], l.points[1][1]])
            .collect();
        assert_eq!(spans, vec![[0., 3.], [7., 10.], [12., 14.]]);
        assert!(page.hatch(&[ring(0., 0., 10., 10.)], 0., 0., 0.2).is_err());
    }
    #[test]
    fn locate_source_respects_geometry_and_entity_kind() {
        let mut workspace = Workspace::default();
        let id = cad_ir::topology::TopologyId(7);
        let face = ProjectionSource::Face(id);
        let edge = ProjectionSource::Edge(id);
        for (geometry, source) in [(1, face), (2, edge), (2, face)] {
            let mut page = Page::default();
            page.line(vec![[0., 0.], [1., 1.]], 0.5, None, Some(source));
            workspace.add("test".into(), Some(cad_ir::GeometryId(geometry)), page);
        }
        assert!(workspace.locate_source(cad_ir::GeometryId(2), edge));
        assert_eq!(workspace.active, Some(2));
        assert_eq!(
            workspace.selected_source(),
            Some((cad_ir::GeometryId(2), edge))
        );
        assert!(!workspace.locate_source(cad_ir::GeometryId(1), edge));
        assert_eq!(workspace.active, Some(2));
        assert!(workspace.locate_source(cad_ir::GeometryId(1), face));
        assert_eq!(workspace.active, Some(1));
    }
    #[test]
    fn overlapping_distinct_sources_are_not_guessed() {
        let id = cad_ir::topology::TopologyId(7);
        let face = ProjectionSource::Face(id);
        let edge = ProjectionSource::Edge(id);
        assert_eq!(unique_pick(&[(face, 1.), (edge, 1.2)], 6., 0.5), None);
        assert_eq!(unique_pick(&[(edge, 1.2), (face, 1.)], 6., 0.5), None);
        assert_eq!(unique_pick(&[(face, 1.), (face, 1.2)], 6., 0.5), Some(face));
        assert_eq!(unique_pick(&[(edge, 3.), (face, 1.)], 6., 0.5), Some(face));
        assert_eq!(unique_pick(&[(face, f32::NAN), (edge, 7.)], 6., 0.5), None);
    }
    #[test]
    fn invalid_paper_lines_are_rejected() {
        let mut page = Page::default();
        page.line(vec![[0., 0.], [f64::NAN, 1.]], 0.5, None, None);
        page.line(vec![[0., 0.], [1., 1.]], 0., None, None);
        page.line(vec![[0., 0.], [1., 1.]], 0.5, Some([0., 1.]), None);
        assert!(page.lines.is_empty());
        page.line(vec![[0., 0.], [1., 1.]], 0.5, Some([1., 1.]), None);
        assert_eq!(page.lines.len(), 1);
    }
    #[test]
    fn sheets_keep_independent_camera_and_stable_id() {
        let mut workspace = Workspace::default();
        workspace.add("a".into(), None, Page::default());
        workspace.sheets[0].zoom = 3.;
        workspace.add("b".into(), None, Page::default());
        assert_eq!(workspace.active, Some(2));
        assert_eq!(workspace.sheets[0].zoom, 3.);
        assert_eq!(workspace.sheets[1].zoom, 1.);
        workspace.sheets.remove(0);
        workspace.add("c".into(), None, Page::default());
        assert_eq!(workspace.active, Some(3));
    }
    #[test]
    fn view_objects_transform_align_and_inject_svg() {
        let mut page = Page::default();
        page.size_mm = [420., 297.];
        page.views = vec!["主视图".into(), "俯视图".into()];
        page.view_anchors = vec![[100., 150.], [250., 150.]];
        page.view_bounds = vec![[[80., 130.], [120., 170.]], [[230., 140.], [270., 160.]]];
        page.begin_view(1);
        page.line(vec![[230., 150.], [270., 150.]], 0.5, None, None);
        page.end_view();
        page.svg = r#"<svg><g data-view="a" data-view-index="0" data-anchor-x="100" data-anchor-y="150"><path d="M 80 150 L 120 150"/></g><g data-view="b" data-view-index="1" data-anchor-x="250" data-anchor-y="150"><path d="M 230 150 L 270 150"/></g></svg>"#.into();
        let mut workspace = Workspace::default();
        workspace.add_with_options("t".into(), None, page, &crate::drawing_sheet::SheetOptions::default());
        let sheet = &mut workspace.sheets[0];
        assert_eq!(sheet.views.len(), 2);
        sheet.views[1].position_mm = [10., 5.];
        let bounds = sheet.view_bounds_mm(1).unwrap();
        assert!((bounds[0][0] - 240.).abs() < 1e-9 && (bounds[1][1] - 165.).abs() < 1e-9);
        sheet.selected_view = Some(1);
        assert!(sheet.align_view(1, ViewAlign::CenterY));
        let bounds = sheet.view_bounds_mm(1).unwrap();
        assert!(((bounds[0][1] + bounds[1][1]) * 0.5 - 150.).abs() < 1e-9);
        assert!(sheet.view_contains(1, [260., 150.]));
        assert!(!sheet.view_contains(1, [400., 20.]));
        let svg = sheet.composed_svg();
        assert!(svg.contains("transform=\"translate("), "transform missing: {svg}");
        sheet.views[1].rotation_deg = 90.;
        let rotated = sheet.view_bounds_mm(1).unwrap();
        assert!((rotated[1][1] - rotated[0][1] - 40.).abs() < 1e-9);
        let composed = sheet.page.compose_svg(&sheet.views);
        assert!(composed.contains("<svg") && composed.contains("stroke-width=\"0.5\""));
    }
    #[test]
    fn append_projection_view_keeps_parent_alignment_axis() {
        let mut temp = Page::default();
        temp.size_mm = [420., 297.];
        temp.views = vec!["俯视图".into()];
        temp.view_anchors = vec![[210., 140.]];
        temp.view_bounds = vec![[[190., 130.], [230., 150.]]];
        temp.begin_view(0);
        temp.line(vec![[190., 140.], [230., 140.]], 0.5, None, None);
        temp.labels.push(PageLabel { position: [210., 120.], text: "俯视图".into(), centred: true, view: Some(0), rotation_deg: 0.0 });
        temp.end_view();
        let mut page = Page::default();
        page.size_mm = [420., 297.];
        page.views = vec!["主视图".into()];
        page.view_anchors = vec![[210., 200.]];
        page.view_bounds = vec![[[170., 180.], [250., 220.]]];
        page.begin_view(0);
        page.line(vec![[170., 200.], [250., 200.]], 0.5, None, None);
        page.end_view();
        let mut workspace = Workspace::default();
        workspace.add_with_options("t".into(), None, page, &crate::drawing_sheet::SheetOptions::default());
        let sheet_id = workspace.active.unwrap();
        let index = workspace.append_projection_view(sheet_id, 0, ProjectionSide::Down, ProjectionView::Top, None, "俯视图".into(), temp).unwrap();
        assert_eq!(index, 1);
        let sheet = &workspace.sheets[0];
        assert_eq!(sheet.views[1].parent, Some(0));
        assert_eq!(sheet.views[1].axis, Some([0., 1.]));
        let base = sheet.view_bounds_mm(0).unwrap();
        let appended = sheet.view_bounds_mm(1).unwrap();
        let base_center_x = (base[0][0] + base[1][0]) * 0.5;
        let appended_center_x = (appended[0][0] + appended[1][0]) * 0.5;
        assert!((base_center_x - appended_center_x).abs() < 1e-9);
        assert!(appended[1][1] < base[0][1]);
        assert!(sheet.composed_svg().contains("stroke"));
    }
}
