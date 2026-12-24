//! Manual annotations (Batch 3): linear dimension, leader note, datum, feature
//! control frame (geometric tolerance), surface roughness, balloon and plain
//! note. Positions are stored in the owning view's paper-local coordinates so
//! they follow the view when it is moved / scaled / rotated, and are rendered
//! as vector strokes + real text in the viewport, SVG, PDF, DXF and PNG.
use crate::drawing_export::text_width_mm;
use serde_json::{json, Value};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ManualKind { Linear, Leader, Datum, Tolerance, Roughness, Balloon, Note }

impl ManualKind {
    pub(crate) const ALL: [Self; 7] = [Self::Linear, Self::Leader, Self::Datum, Self::Tolerance, Self::Roughness, Self::Balloon, Self::Note];
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Linear => "线性尺寸", Self::Leader => "引出说明", Self::Datum => "基准符号",
            Self::Tolerance => "形位公差框", Self::Roughness => "表面粗糙度", Self::Balloon => "序号圆环", Self::Note => "文字注释",
        }
    }
    pub(crate) fn key(self) -> &'static str {
        match self {
            Self::Linear => "linear", Self::Leader => "leader", Self::Datum => "datum",
            Self::Tolerance => "tolerance", Self::Roughness => "roughness", Self::Balloon => "balloon", Self::Note => "note",
        }
    }
    pub(crate) fn from_key(key: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|kind| kind.key() == key)
    }
    /// Two-point annotations are placed by clicking a start and an end point;
    /// the other kinds are anchored by a single click.
    pub(crate) fn is_two_point(self) -> bool {
        matches!(self, Self::Linear | Self::Leader)
    }
    pub(crate) fn default_text(self) -> &'static str {
        match self {
            Self::Linear => "",
            Self::Leader => "技术要求",
            Self::Datum => "A",
            Self::Tolerance => "⌖ | ⌀0.05 | A",
            Self::Roughness => "Ra 3.2",
            Self::Balloon => "1",
            Self::Note => "技术要求",
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ManualAnnotation {
    pub(crate) id: u64,
    pub(crate) kind: ManualKind,
    /// Owning view index; `None` places it in sheet space.
    pub(crate) view: Option<usize>,
    /// Anchor point (dimension first point / leader tip / symbol origin / text origin).
    pub(crate) from: [f64; 2],
    /// Second point (dimension second point / leader end); ignored by symbols.
    pub(crate) to: [f64; 2],
    pub(crate) text: String,
    /// Base text height in paper millimetres (user adjustable).
    pub(crate) height: f64,
}

impl ManualAnnotation {
    pub(crate) fn to_json(&self) -> Value {
        json!({
            "id": self.id, "kind": self.kind.key(), "view": self.view,
            "from": self.from, "to": self.to, "text": self.text, "height": self.height,
        })
    }
    pub(crate) fn from_json(value: &Value) -> Option<Self> {
        let kind = ManualKind::from_key(value.get("kind")?.as_str()?)?;
        let point = |key: &str| -> Option<[f64; 2]> {
            let arr = value.get(key)?.as_array()?;
            let x = arr.first()?.as_f64()?;
            let y = arr.get(1)?.as_f64()?;
            (x.is_finite() && y.is_finite()).then_some([x, y])
        };
        Some(Self {
            id: value.get("id").and_then(Value::as_u64).unwrap_or(1),
            kind,
            view: value.get("view").and_then(Value::as_u64).map(|v| v as usize),
            from: point("from")?,
            to: point("to").unwrap_or_else(|| point("from").unwrap()),
            text: value.get("text").and_then(Value::as_str).unwrap_or(kind.default_text()).to_owned(),
            height: value.get("height").and_then(Value::as_f64)
                .filter(|value| value.is_finite() && (1.0..=30.0).contains(value))
                .unwrap_or(3.5),
        })
    }
    /// Dimension value text from the two measured points (view-local mm).
    pub(crate) fn measured_value(&self) -> f64 {
        (self.to[0] - self.from[0]).hypot(self.to[1] - self.from[1])
    }
}

#[derive(Clone, Debug)]
pub(crate) struct LocalText {
    pub(crate) position: [f64; 2],
    pub(crate) text: String,
    pub(crate) height: f64,
    pub(crate) centred: bool,
    pub(crate) rotation_deg: f32,
}

fn circle(center: [f64; 2], radius: f64) -> Vec<[f64; 2]> {
    (0..=32).map(|k| {
        let t = k as f64 * std::f64::consts::TAU / 32.0;
        [center[0] + radius * t.cos(), center[1] + radius * t.sin()]
    }).collect()
}

/// Build vector geometry for one manual annotation in view-local paper mm.
/// Returns `(lines, texts)`; `height` is the base text height (mm).
pub(crate) fn annotation_primitives(ann: &ManualAnnotation, height: f64) -> (Vec<Vec<[f64; 2]>>, Vec<LocalText>) {
    let h = height.max(1.5);
    let mut lines: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut texts: Vec<LocalText> = Vec::new();
    let a = ann.from;
    let b = ann.to;
    match ann.kind {
        ManualKind::Linear => {
            let d = [b[0] - a[0], b[1] - a[1]];
            let len = d[0].hypot(d[1]);
            if len < 1e-6 { return (lines, texts); }
            let dir = [d[0] / len, d[1] / len];
            let normal = [-dir[1], dir[0]];
            let offset = h * 2.6;
            let da = [a[0] + normal[0] * offset, a[1] + normal[1] * offset];
            let db = [b[0] + normal[0] * offset, b[1] + normal[1] * offset];
            // Extension lines with a small gap from the feature and overshoot past the dimension line.
            let gap = 1.2;
            lines.push(vec![[a[0] + normal[0] * gap, a[1] + normal[1] * gap], [da[0] + normal[0] * 1.6, da[1] + normal[1] * 1.6]]);
            lines.push(vec![[b[0] + normal[0] * gap, b[1] + normal[1] * gap], [db[0] + normal[0] * 1.6, db[1] + normal[1] * 1.6]]);
            lines.push(vec![da, db]);
            for (tip, sign) in [(da, 1.0_f64), (db, -1.0_f64)] {
                lines.push(vec![tip, [tip[0] + dir[0] * sign * 2.2 + normal[0] * 0.7, tip[1] + dir[1] * sign * 2.2 + normal[1] * 0.7]]);
                lines.push(vec![tip, [tip[0] + dir[0] * sign * 2.2 - normal[0] * 0.7, tip[1] + dir[1] * sign * 2.2 - normal[1] * 0.7]]);
            }
            let vertical = dir[1].abs() > dir[0].abs();
            let text = if ann.text.trim().is_empty() {
                let mut s = format!("{:.2}", len);
                while s.contains('.') && s.ends_with('0') { s.pop(); }
                if s.ends_with('.') { s.pop(); }
                s
            } else { ann.text.clone() };
            let mid = [(da[0] + db[0]) * 0.5, (da[1] + db[1]) * 0.5];
            let lift = h * 0.95;
            texts.push(LocalText {
                position: [mid[0] + normal[0] * lift, mid[1] + normal[1] * lift],
                text, height: h, centred: true, rotation_deg: if vertical { -90.0 } else { 0.0 },
            });
        }
        ManualKind::Leader => {
            let d = [b[0] - a[0], b[1] - a[1]];
            let len = d[0].hypot(d[1]);
            if len < 1e-6 { return (lines, texts); }
            let dir = [d[0] / len, d[1] / len];
            let normal = [-dir[1], dir[0]];
            lines.push(vec![a, b]);
            lines.push(vec![a, [a[0] + dir[0] * 2.2 + normal[0] * 0.7, a[1] + dir[1] * 2.2 + normal[1] * 0.7]]);
            lines.push(vec![a, [a[0] + dir[0] * 2.2 - normal[0] * 0.7, a[1] + dir[1] * 2.2 - normal[1] * 0.7]]);
            texts.push(LocalText { position: [b[0] + 1.2, b[1] + h * 0.55], text: ann.text.clone(), height: h, centred: false, rotation_deg: 0.0 });
        }
        ManualKind::Datum => {
            // Triangle on the feature, stem up to a square box with the datum letter.
            let p1 = [a[0] - h * 0.5, a[1] + h * 0.75];
            let p2 = [a[0] + h * 0.5, a[1] + h * 0.75];
            lines.push(vec![a, p1, p2, a]);
            lines.push(vec![[a[0], a[1] + h * 0.75], [a[0], a[1] + h * 1.35]]);
            let box_size = h * 1.25;
            let bx0 = a[0] - box_size * 0.5;
            let bx1 = a[0] + box_size * 0.5;
            let by0 = a[1] + h * 1.35;
            let by1 = by0 + box_size;
            lines.push(vec![[bx0, by0], [bx1, by0], [bx1, by1], [bx0, by1], [bx0, by0]]);
            texts.push(LocalText { position: [a[0], (by0 + by1) * 0.5], text: ann.text.clone(), height: h * 0.9, centred: true, rotation_deg: 0.0 });
        }
        ManualKind::Tolerance => {
            let hbox = h * 2.1;
            let width = (text_width_mm(&ann.text, h * 0.9) + h * 1.4).max(hbox * 1.6);
            let x0 = a[0];
            let y0 = a[1];
            lines.push(vec![[x0, y0], [x0 + width, y0], [x0 + width, y0 + hbox], [x0, y0 + hbox], [x0, y0]]);
            // '|' separators become compartment dividers.
            let mut cursor = 0.0;
            for part in ann.text.split('|') {
                cursor += text_width_mm(part, h * 0.9) + h * 0.7;
                if cursor < width - h * 0.6 {
                    lines.push(vec![[x0 + cursor, y0], [x0 + cursor, y0 + hbox]]);
                }
            }
            let display = ann.text.replace('|', "  ");
            texts.push(LocalText { position: [x0 + width * 0.5, y0 + hbox * 0.5], text: display, height: h * 0.9, centred: true, rotation_deg: 0.0 });
        }
        ManualKind::Roughness => {
            let sx = a[0];
            let sy = a[1];
            lines.push(vec![[sx, sy], [sx + h * 0.38, sy + h * 0.8], [sx + h * 1.35, sy - h * 0.7]]);
            lines.push(vec![[sx + h * 0.16, sy - h * 0.02], [sx + h * 1.08, sy - h * 0.02]]);
            texts.push(LocalText { position: [sx + h * 1.5, sy + h * 0.2], text: ann.text.clone(), height: h * 0.85, centred: false, rotation_deg: 0.0 });
        }
        ManualKind::Balloon => {
            let radius = h * 1.15;
            lines.push(circle(a, radius));
            texts.push(LocalText { position: a, text: ann.text.clone(), height: h * 0.9, centred: true, rotation_deg: 0.0 });
        }
        ManualKind::Note => {
            texts.push(LocalText { position: a, text: ann.text.clone(), height: h, centred: false, rotation_deg: 0.0 });
        }
    }
    (lines, texts)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ann(kind: ManualKind, text: &str) -> ManualAnnotation {
        ManualAnnotation { id: 1, kind, view: Some(0), from: [50., 50.], to: [80., 50.], text: text.into(), height: 3.5 }
    }

    #[test]
    fn manual_kinds_roundtrip_json() {
        for kind in ManualKind::ALL {
            let a = ann(kind, "X");
            let parsed = ManualAnnotation::from_json(&a.to_json()).unwrap();
            assert_eq!(parsed, a);
        }
        assert!(ManualAnnotation::from_json(&json!({"kind":"unknown","from":[0,0]})).is_none());
    }

    #[test]
    fn linear_dimension_measures_and_formats_value() {
        let a = ann(ManualKind::Linear, "");
        let (lines, texts) = annotation_primitives(&a, 3.5);
        assert!(lines.len() >= 5);
        assert_eq!(texts.len(), 1);
        assert_eq!(texts[0].text, "30");
        assert!(texts[0].centred);
        // Horizontal dimension keeps horizontal text.
        assert_eq!(texts[0].rotation_deg, 0.0);
        // Vertical dimension rotates the value text.
        let mut v = a.clone();
        v.to = [50., 80.];
        let (_, texts) = annotation_primitives(&v, 3.5);
        assert_eq!(texts[0].rotation_deg, -90.0);
    }

    #[test]
    fn symbols_emit_frames_boxes_and_text() {
        for kind in [ManualKind::Datum, ManualKind::Tolerance, ManualKind::Roughness, ManualKind::Balloon, ManualKind::Leader, ManualKind::Note] {
            let (lines, texts) = annotation_primitives(&ann(kind, "Ra 3.2"), 3.5);
            assert_eq!(texts.len(), 1, "{kind:?}");
            if kind != ManualKind::Note { assert!(!lines.is_empty(), "{kind:?}"); }
        }
        let (_, texts) = annotation_primitives(&ann(ManualKind::Tolerance, "⌖ | ⌀0.05 | A"), 3.5);
        assert!(texts[0].text.contains("⌀0.05"));
    }
}
