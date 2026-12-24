//! Drawing-sheet presentation only. All curves, visibility and annotation
//! evidence originate from the existing HLR/Quiddity pipelines.
use std::fmt::Write;
use quiddity::kernel::hlr::Exact;
use crate::drawing_engine::{DrawingLineClass, DrawingView, SectionContours};
use crate::machining::legacy_quiddity::{DrawingAnnotationCandidate, DrawingAnnotationKind, ProjectionSource, ProjectionView};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Paper { A4, A3, A2, A1, A0 }
impl Paper {
    pub(crate) const ALL: [Self;5] = [Self::A4,Self::A3,Self::A2,Self::A1,Self::A0];
    pub(crate) fn label(self) -> &'static str {
        match self { Self::A4=>"A4",Self::A3=>"A3",Self::A2=>"A2",Self::A1=>"A1",Self::A0=>"A0" }
    }
    pub(crate) fn from_label(label: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|paper| paper.label() == label)
    }
    pub(crate) fn dimensions(self, landscape: bool) -> [f64;2] {
        let (w,h) = match self { Self::A4=>(297.,210.),Self::A3=>(420.,297.),Self::A2=>(594.,420.),Self::A1=>(841.,594.),Self::A0=>(1189.,841.) };
        if landscape { [w,h] } else { [h,w] }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SheetScale { Auto, Ten, Five, Two, One, Half, Fifth, Tenth, Twentieth, Fiftieth, Hundredth, TwoHundredth, FiveHundredth, Thousandth }
impl SheetScale {
    pub(crate) const ALL: [Self;14] = [Self::Auto,Self::Ten,Self::Five,Self::Two,Self::One,Self::Half,Self::Fifth,Self::Tenth,Self::Twentieth,Self::Fiftieth,Self::Hundredth,Self::TwoHundredth,Self::FiveHundredth,Self::Thousandth];
    pub(crate) fn label(self) -> &'static str {
        match self {Self::Auto=>"自动适配",Self::Ten=>"10:1",Self::Five=>"5:1",Self::Two=>"2:1",Self::One=>"1:1",Self::Half=>"1:2",Self::Fifth=>"1:5",Self::Tenth=>"1:10",Self::Twentieth=>"1:20",Self::Fiftieth=>"1:50",Self::Hundredth=>"1:100",Self::TwoHundredth=>"1:200",Self::FiveHundredth=>"1:500",Self::Thousandth=>"1:1000"}
    }
    pub(crate) fn from_label(label: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|scale| *scale != Self::Auto && scale.label() == label)
    }
    fn ratio(self) -> Option<f64> {
        match self {Self::Auto=>None,Self::Ten=>Some(10.),Self::Five=>Some(5.),Self::Two=>Some(2.),Self::One=>Some(1.),Self::Half=>Some(0.5),Self::Fifth=>Some(0.2),Self::Tenth=>Some(0.1),Self::Twentieth=>Some(0.05),Self::Fiftieth=>Some(0.02),Self::Hundredth=>Some(0.01),Self::TwoHundredth=>Some(0.005),Self::FiveHundredth=>Some(0.002),Self::Thousandth=>Some(0.001)}
    }
}

/// BOM table corner placement (inside the drawing frame).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BomCorner { TopLeft, TopRight, BottomLeft, BottomRight }
impl BomCorner {
    pub(crate) const ALL: [Self;4] = [Self::TopRight, Self::TopLeft, Self::BottomLeft, Self::BottomRight];
    pub(crate) fn label(self) -> &'static str {
        match self { Self::TopLeft=>"左上", Self::TopRight=>"右上", Self::BottomLeft=>"左下", Self::BottomRight=>"右下" }
    }
    fn key(self) -> &'static str {
        match self { Self::TopLeft=>"top_left", Self::TopRight=>"top_right", Self::BottomLeft=>"bottom_left", Self::BottomRight=>"bottom_right" }
    }
    fn from_key(key: &str) -> Self {
        match key { "top_left"=>Self::TopLeft, "bottom_left"=>Self::BottomLeft, "bottom_right"=>Self::BottomRight, _=>Self::TopRight }
    }
}
impl Default for BomCorner { fn default() -> Self { Self::TopRight } }

/// Simple annotation style scheme: dimensions, balloons, BOM table, general
/// tolerance, fit note and surface roughness. One persisted block applied when
/// a sheet is generated (自动出图 / 批量出图) and stored on the sheet; it mirrors
/// the sparse Spec keys Draftwright uses for the same six annotation groups.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct AnnotationStyle {
    /// 尺寸：小数位数（0–4）与尾零处理。
    pub(crate) dimension_decimals: u8,
    pub(crate) dimension_trim_zeros: bool,
    /// 参考尺寸用括号代替 “REF” 后缀（Draftwright `style: "reference"`）。
    pub(crate) reference_parens: bool,
    /// 引出序号：按 BOM 行生成编号圆环与引线（指向首个视图）。
    pub(crate) balloon_enabled: bool,
    pub(crate) balloon_diameter_mm: f64,
    pub(crate) balloon_text_mm: f64,
    pub(crate) balloon_leader_mm: f64,
    /// BOM 明细表。
    pub(crate) bom_enabled: bool,
    pub(crate) bom_corner: BomCorner,
    pub(crate) bom_row_height_mm: f64,
    pub(crate) bom_text_mm: f64,
    /// 每行 `名称,数量,材料,备注`（可选首列序号）；留空时按标题与材料自动生成一行。
    pub(crate) bom_rows: String,
    /// 公差 / 配合注记（显示在标题栏上方）。
    pub(crate) general_tolerance: String,
    pub(crate) fit_note: String,
    /// 粗糙度：其余表面 Ra 值（µm）。
    pub(crate) roughness_enabled: bool,
    pub(crate) roughness_ra: f64,
    pub(crate) roughness_remove_material: bool,
}
impl Default for AnnotationStyle {
    fn default() -> Self {
        Self {
            dimension_decimals: 2,
            dimension_trim_zeros: true,
            reference_parens: false,
            balloon_enabled: false,
            balloon_diameter_mm: 8.0,
            balloon_text_mm: 3.5,
            balloon_leader_mm: 8.0,
            bom_enabled: false,
            bom_corner: BomCorner::TopRight,
            bom_row_height_mm: 7.0,
            bom_text_mm: 3.0,
            bom_rows: String::new(),
            general_tolerance: String::new(),
            fit_note: String::new(),
            roughness_enabled: false,
            roughness_ra: 3.2,
            roughness_remove_material: true,
        }
    }
}
impl AnnotationStyle {
    /// Persisted JSON form (stored on each sheet in the drawing document).
    pub(crate) fn to_json(&self) -> serde_json::Value {
        serde_json::json!({
            "dimension_decimals": self.dimension_decimals,
            "dimension_trim_zeros": self.dimension_trim_zeros,
            "reference_parens": self.reference_parens,
            "balloon_enabled": self.balloon_enabled,
            "balloon_diameter_mm": self.balloon_diameter_mm,
            "balloon_text_mm": self.balloon_text_mm,
            "balloon_leader_mm": self.balloon_leader_mm,
            "bom_enabled": self.bom_enabled,
            "bom_corner": self.bom_corner.key(),
            "bom_row_height_mm": self.bom_row_height_mm,
            "bom_text_mm": self.bom_text_mm,
            "bom_rows": self.bom_rows,
            "general_tolerance": self.general_tolerance,
            "fit_note": self.fit_note,
            "roughness_enabled": self.roughness_enabled,
            "roughness_ra": self.roughness_ra,
            "roughness_remove_material": self.roughness_remove_material,
        })
    }
    pub(crate) fn from_json(value: &serde_json::Value) -> Self {
        let mut style = Self::default();
        if !value.is_object() { return style; }
        let flag = |key: &str, target: &mut bool| { if let Some(v) = value.get(key).and_then(serde_json::Value::as_bool) { *target = v; } };
        let number = |key: &str, target: &mut f64| { if let Some(v) = value.get(key).and_then(serde_json::Value::as_f64).filter(|v| v.is_finite()) { *target = v; } };
        let text = |key: &str, target: &mut String| { if let Some(v) = value.get(key).and_then(serde_json::Value::as_str) { *target = v.to_owned(); } };
        if let Some(v) = value.get("dimension_decimals").and_then(serde_json::Value::as_u64) { style.dimension_decimals = v.min(4) as u8; }
        flag("dimension_trim_zeros", &mut style.dimension_trim_zeros);
        flag("reference_parens", &mut style.reference_parens);
        flag("balloon_enabled", &mut style.balloon_enabled);
        number("balloon_diameter_mm", &mut style.balloon_diameter_mm);
        number("balloon_text_mm", &mut style.balloon_text_mm);
        number("balloon_leader_mm", &mut style.balloon_leader_mm);
        flag("bom_enabled", &mut style.bom_enabled);
        if let Some(key) = value.get("bom_corner").and_then(serde_json::Value::as_str) { style.bom_corner = BomCorner::from_key(key); }
        number("bom_row_height_mm", &mut style.bom_row_height_mm);
        number("bom_text_mm", &mut style.bom_text_mm);
        text("bom_rows", &mut style.bom_rows);
        text("general_tolerance", &mut style.general_tolerance);
        text("fit_note", &mut style.fit_note);
        flag("roughness_enabled", &mut style.roughness_enabled);
        number("roughness_ra", &mut style.roughness_ra);
        flag("roughness_remove_material", &mut style.roughness_remove_material);
        style.sanitized()
    }
    /// True when any style extra (balloon / BOM / notes / roughness) is enabled.
    pub(crate) fn has_sheet_extras(&self) -> bool {
        self.balloon_enabled || self.bom_enabled || !self.general_tolerance.trim().is_empty()
            || !self.fit_note.trim().is_empty() || self.roughness_enabled
    }
    /// Clamp user-entered values to sane paper dimensions.
    fn sanitized(&self) -> Self {
        let mut s = self.clone();
        s.dimension_decimals = s.dimension_decimals.min(4);
        let finite = |v: f64, lo: f64, hi: f64, fallback: f64| if v.is_finite() { v.clamp(lo, hi) } else { fallback };
        s.balloon_diameter_mm = finite(s.balloon_diameter_mm, 4.0, 30.0, 8.0);
        s.balloon_text_mm = finite(s.balloon_text_mm, 1.5, 10.0, 3.5);
        s.balloon_leader_mm = finite(s.balloon_leader_mm, 2.0, 60.0, 8.0);
        s.bom_row_height_mm = finite(s.bom_row_height_mm, 4.0, 20.0, 7.0);
        s.bom_text_mm = finite(s.bom_text_mm, 1.5, 8.0, 3.0);
        s.roughness_ra = finite(s.roughness_ra, 0.001, 1000.0, 3.2);
        s
    }
    /// Format a native PMI text for display: numeric tokens are rounded to the
    /// configured decimals (trailing zeros trimmed when requested) while every
    /// prefix/suffix (⌀, R, PCD, 2×, REF, words) is preserved.
    pub(crate) fn format_text(&self, text: &str, reference_only: bool) -> String {
        let decimals = self.dimension_decimals.min(4) as usize;
        let mut out = String::with_capacity(text.len() + 4);
        let chars: Vec<char> = text.chars().collect();
        let mut i = 0;
        while i < chars.len() {
            let c = chars[i];
            if c.is_ascii_digit() {
                let start = i;
                while i < chars.len() && chars[i].is_ascii_digit() { i += 1; }
                if i + 1 < chars.len() && chars[i] == '.' && chars[i + 1].is_ascii_digit() {
                    i += 1;
                    while i < chars.len() && chars[i].is_ascii_digit() { i += 1; }
                }
                let token: String = chars[start..i].iter().collect();
                let formatted = match token.parse::<f64>() {
                    Ok(value) if value.is_finite() => {
                        let mut s = format!("{value:.decimals$}");
                        if self.dimension_trim_zeros && s.contains('.') {
                            while s.ends_with('0') { s.pop(); }
                            if s.ends_with('.') { s.pop(); }
                        }
                        s
                    }
                    _ => token,
                };
                out.push_str(&formatted);
            } else {
                out.push(c);
                i += 1;
            }
        }
        if reference_only && self.reference_parens {
            let trimmed = out.trim_end();
            let body = trimmed.strip_suffix(" REF").or_else(|| trimmed.strip_suffix("REF")).map(str::trim_end).unwrap_or(trimmed);
            if !body.is_empty() && !(body.starts_with('(') && body.ends_with(')')) {
                return format!("({body})");
            }
        }
        out
    }
}

#[derive(Clone, Debug)]
pub(crate) struct SheetOptions {
    pub(crate) style: AnnotationStyle,
    pub(crate) paper: Paper,
    pub(crate) landscape: bool,
    pub(crate) frame: bool,
    pub(crate) title_block: bool,
    pub(crate) drawing_number: String,
    pub(crate) author: String,
    pub(crate) revision: String,
    pub(crate) material: String,
    pub(crate) checker: String,
    pub(crate) binding_margin_mm: f64,
    pub(crate) frame_margin_mm: f64,
    pub(crate) frame_line_mm: f64,
    pub(crate) scale: SheetScale,
    pub(crate) first_angle: bool,
    pub(crate) isometric: bool,
    pub(crate) hidden: bool,
    pub(crate) smooth: bool,
    pub(crate) outline_mm: f64,
    pub(crate) thin_mm: f64,
    pub(crate) annotation_text_mm: f64,
    pub(crate) annotation_stroke_mm: f64,
    pub(crate) hidden_dash_mm: f64,
    pub(crate) hidden_gap_mm: f64,
    pub(crate) annotations: bool,
    pub(crate) feature_reference_notes: bool,
    pub(crate) centerlines: bool,
    pub(crate) hatch: bool,
    pub(crate) hatch_spacing_mm: f64,
    pub(crate) hatch_angle_deg: f64,
    pub(crate) allow_reference_backend: bool,
    pub(crate) template: String,
    /// View captions to leave off the sheet (e.g. `等轴测`, `右视图`), from
    /// the sparse Spec `views.iso/side/omit` keys.
    pub(crate) omit_views: Vec<String>,
    /// `auto` (native PMI only), `baseline` (from the smallest edge) or
    /// `chain` (adjacent spans) for extra linear dimensions built from the
    /// verified native hole/centerline coordinates.
    pub(crate) dimension_scheme: String,
    /// `auto`, `always` or `off`: hole table listing the verified native
    /// circle centres and diameters.
    pub(crate) hole_table: String,
}
impl Default for SheetOptions {
    fn default() -> Self {
        Self {paper:Paper::A3,landscape:true,frame:true,title_block:true,drawing_number:String::new(),author:String::new(),revision:String::new(),material:String::new(),checker:String::new(),style:AnnotationStyle::default(),
            binding_margin_mm:20.,frame_margin_mm:10.,frame_line_mm:0.5,
            scale:SheetScale::Auto,first_angle:true,isometric:true,hidden:true,smooth:false,outline_mm:0.5,thin_mm:0.25,
            annotation_text_mm:3.5,annotation_stroke_mm:0.25,hidden_dash_mm:3.,hidden_gap_mm:1.5,annotations:false,feature_reference_notes:false,centerlines:false,hatch:true,hatch_spacing_mm:3.,hatch_angle_deg:45.,allow_reference_backend:false,template:"Drafton default".into(),omit_views:Vec::new(),dimension_scheme:"auto".into(),hole_table:"auto".into()}
    }
}
impl SheetOptions {
    pub(crate) fn drawing_defaults() -> Self {
        Self { annotations: true, feature_reference_notes: true, centerlines: true, ..Self::default() }
    }

    pub(crate) fn has_native_annotations(&self) -> bool {
        self.annotations || self.feature_reference_notes || self.centerlines
    }
}

pub(crate) struct SheetInput<'a> {
    pub(crate) view: ProjectionView,
    pub(crate) drawing: &'a DrawingView,
    pub(crate) annotations: &'a [DrawingAnnotationCandidate],
    pub(crate) backend: &'a str,
    pub(crate) section: Option<&'a SectionContours>,
}

#[derive(Clone, Copy, Debug)]
struct Bounds { min:[f64;2], max:[f64;2] }
impl Bounds {
    fn empty()->Self { Self{min:[f64::INFINITY;2],max:[f64::NEG_INFINITY;2]} }
    fn include(&mut self,p:[f64;2])->Result<(),String> {
        if !p.iter().all(|x|x.is_finite()) {return Err("投影或标注包含非有限坐标".into());}
        for (i,x) in p.into_iter().enumerate(){self.min[i]=self.min[i].min(x);self.max[i]=self.max[i].max(x);}
        Ok(())
    }
    fn valid(self)->bool {self.min.iter().chain(self.max.iter()).all(|x|x.is_finite())}
    fn midpoint(self,i:usize)->f64 {(self.min[i]+self.max[i])*0.5}
    fn span(self,i:usize)->f64 {(self.max[i]-self.min[i]).max(1e-9)}
    fn union_axis(&mut self,other:Self,i:usize){self.min[i]=self.min[i].min(other.min[i]);self.max[i]=self.max[i].max(other.max[i]);}
}

fn mapped(_view:ProjectionView,p:[f64;2])->[f64;2] {p}
fn visible(class:DrawingLineClass,options:&SheetOptions)->bool {
    (options.hidden || !class.is_hidden()) && (options.smooth || !matches!(class,DrawingLineClass::VisibleSmooth|DrawingLineClass::HiddenSmooth))
}
fn show_annotation(a:&DrawingAnnotationCandidate, o:&SheetOptions)->bool {
    if a.kind==DrawingAnnotationKind::HoleCenterline {o.centerlines} else {o.annotations}
}
fn xml(s:&str)->String {s.replace('&',"&amp;").replace('<',"&lt;").replace('>',"&gt;").replace('"',"&quot;").replace('\'',"&apos;")}
/// Preserve the native plan verbatim, without inventing drawing anchors.
pub(crate) fn attach_native_dimension_plan(mut svg:String, inventory:&serde_json::Value, geometry_id:u64)->Result<String,String>{
    if inventory["schema"]!="drafton.quiddity-dimension-requirements.v1"
        || inventory["geometry_id"].as_u64()!=Some(geometry_id)
        || inventory["status"]!="draft_requirements_not_final_dimensions"
        || !matches!(inventory["dimension_anchor_status"].as_str(),Some("not_resolved"|"native_partial"))
        || !inventory["required"].is_array() || !inventory["conveyed"].is_array(){
        return Err("原版尺寸规划身份或契约不匹配".into());
    }
    let end=svg.rfind("</svg>").ok_or("SVG 结构不完整")?;
    if svg.contains("id=\"quiddity-dimension-plan\""){return Err("SVG 已包含原版尺寸规划".into());}
    let json=serde_json::to_string(inventory).map_err(|e|format!("尺寸规划序列化失败：{e}"))?;
    let status=if inventory["dimension_anchor_status"]=="native_partial"{"partial-native-placement"}else{"unplaced-native-requirements"};
    let metadata=format!("<metadata id=\"quiddity-dimension-plan\" data-status=\"{status}\">{}</metadata>\n",xml(&json));
    svg.insert_str(end,&metadata);
    Ok(svg)
}

fn source(source:ProjectionSource)->(&'static str,u64) {match source {ProjectionSource::Face(id)=>("face",id.0),ProjectionSource::Edge(id)=>("edge",id.0)}}

/// SVG supports exact straight lines and elliptical arcs. The rational spline
/// payload is preserved as original parameters, while SVG displays the engine's
/// sampled points; never advertise a polyline as an exact spline.
pub(crate) fn exact_metadata(exact:&Exact)->Result<serde_json::Value,String>{
    let value=match exact{
        Exact::Line(a,b)=>serde_json::json!({"type":"line","start":a,"end":b}),
        Exact::Conic{centre,radii,x_axis,y_axis,t0,t1}=>serde_json::json!({
            "type":"conic","centre":centre,"radii":radii,"x_axis":x_axis,"y_axis":y_axis,"t0":t0,"t1":t1}),
        Exact::Nurbs{degree,poles,weights,knots,t0,t1}=>serde_json::json!({
            "type":"nurbs","degree":degree,"poles":poles,"weights":weights,"knots":knots,"t0":t0,"t1":t1}),
        _=>return Err("未支持的原版精确投影曲线类型".into()),
    };
    fn has_null(value:&serde_json::Value)->bool{
        match value{
            serde_json::Value::Null=>true,
            serde_json::Value::Array(items)=>items.iter().any(has_null),
            serde_json::Value::Object(items)=>items.values().any(has_null),
            _=>false,
        }
    }
    if has_null(&value){return Err("原版精确参数包含非有限值".into());}
    Ok(value)
}

fn include_exact_bounds(b:&mut Bounds,view:ProjectionView,exact:&Exact)->Result<(),String>{
    let (t0,t1)=exact.range();
    if !t0.is_finite()||!t1.is_finite(){return Err("精确曲线参数区间无效".into());}
    for t in [t0,t1]{b.include(mapped(view,exact.at(t)))?;}
    if let Exact::Conic{radii,x_axis,y_axis,..}=exact{
        let lo=t0.min(t1);let hi=t0.max(t1);
        // Extrema of the original ellipse over the original trimmed interval.
        // Do not estimate a circle/ellipse from tessellated samples.
        for i in 0..2{
            let angle=(radii[1]*y_axis[i]).atan2(radii[0]*x_axis[i]);
            for base in [angle,angle+std::f64::consts::PI]{
                let t=base+((lo-base)/std::f64::consts::TAU).ceil()*std::f64::consts::TAU;
                if t>=lo&&t<=hi{b.include(mapped(view,exact.at(t)))?;}
            }
        }
    }
    Ok(())
}

fn svg_curve_path(points:&[[f64;2]],exact:Option<&Exact>,scale:f64,map:impl Fn([f64;2])->[f64;2])
    ->Result<(String,&'static str,Option<serde_json::Value>),String>{
    let mut path=String::new();
    let metadata=exact.map(exact_metadata).transpose()?;
    let representation=match exact{
        Some(Exact::Line(a,b))=>{
            let [x0,y0]=map(*a);let [x1,y1]=map(*b);
            let _=write!(path,"M {x0:.9} {y0:.9} L {x1:.9} {y1:.9}");
            "exact-line"
        }
        Some(curve @ Exact::Conic{radii,x_axis,y_axis,t0,t1,..})=>{
            let span=t1-t0;
            if radii.iter().any(|r|!r.is_finite()||*r<=0.)||!span.is_finite()||span.abs()>std::f64::consts::TAU+1e-6||span.abs()<1e-12{
                return Err("原版椭圆弧参数无效或超出单周期".into());
            }
            let parts=(span.abs()/std::f64::consts::PI).ceil().max(1.) as usize;
            let [x0,y0]=map(curve.at(*t0));
            let _=write!(path,"M {x0:.9} {y0:.9}");
            // The sheet map reflects Y. Preserve the handedness of the two
            // original ellipse axes and the sign of its trimmed parameter.
            let rotation=(-x_axis[1]).atan2(x_axis[0]).to_degrees();
            let det=-(x_axis[0]*y_axis[1]-x_axis[1]*y_axis[0]);
            if det.abs()<0.99{return Err("原版椭圆坐标轴不正交".into());}
            let sweep=u8::from(span*det>0.);
            for i in 1..=parts{
                let t=t0+span*i as f64/parts as f64;
                let [x,y]=map(curve.at(t));
                let _=write!(path," A {:.9} {:.9} {rotation:.9} 0 {sweep} {x:.9} {y:.9}",radii[0]*scale,radii[1]*scale);
            }
            "exact-conic"
        }
        _=>{
            for (i,&p) in points.iter().enumerate(){let [x,y]=map(p);let _=write!(path,"{} {x:.9} {y:.9} ",if i==0{"M"}else{"L"});}
            if exact.is_some(){"sampled-nurbs-with-exact-data"}else{"sampled-upstream"}
        }
    };
    Ok((path,representation,metadata))
}

/// Native strokes are already laid out by Haecceity, including text glyphs.
/// The sheet only maps model coordinates to paper and applies line style.
#[derive(Clone, Debug)]
pub(crate) struct NativeDimension {
    pub(crate) view:ProjectionView,
    pub(crate) id:String,
    pub(crate) claim_ids:Vec<String>,
    pub(crate) text:String,
    pub(crate) face_ids:Vec<u64>,
    pub(crate) section_only:bool,
    pub(crate) reference_only:bool,
    pub(crate) polylines:Vec<Vec<[f64;2]>>,
}


#[derive(Clone)]
pub(crate) struct NativeCenterline {
    view:ProjectionView,
    id:String,
    face_ids:Vec<u64>,
    rim_ids:Vec<u64>,
    centre:[f64;2],
    radius:f64,
    pitch_circle:bool,
    axis_segment:Option<[[f64;2];2]>,
    axis_evidence:Vec<serde_json::Value>,
    section_only:bool,
}

pub(crate) fn centerline_report(marks:&[NativeCenterline])->serde_json::Value{
    serde_json::json!({"status":"native_bound_sheet_decoration_only","count":marks.len(),
        "marks":marks.iter().map(|m|serde_json::json!({"source_id":m.id,"view":m.view.label(),
            "kind":if m.axis_segment.is_some(){"axis"}else if m.pitch_circle{"pitch_circle"}else{"cross"},"face_topology_ids":m.face_ids,
            "rim_edge_topology_ids":m.rim_ids,"centre_mm":m.centre,"radius_mm":m.radius,
            "axis_segment_mm":m.axis_segment,"section_only":m.section_only,
            "axis_projection_sources":m.axis_evidence.iter().map(|r|serde_json::json!({"source_kind":r["source_kind"],"topology_id":r["topology_id"],"segment_index":r["segment_index"]})).collect::<Vec<_>>() })).collect::<Vec<_>>()})
}

/// A sheet decoration, not a new recognised feature or physical projected
/// edge. Only a complete, visible, exact HLR circle on the already-bound
/// native stage qualifies. Never fit a circle to points or search other faces.
fn circular_rim(row:&serde_json::Value,view:ProjectionView,centre:[f64;2],radius:f64)->Option<u64>{
    if row["source_kind"]!="edge"||row["hidden"]!=false||row["view"].as_str()!=Some(view.label())||row["exact"]["type"]!="conic"{return None;}
    let exact=&row["exact"];
    let c=serde_json::from_value::<[f64;2]>(exact["centre"].clone()).ok()?;
    let r=serde_json::from_value::<[f64;2]>(exact["radii"].clone()).ok()?;
    let span=(exact["t1"].as_f64()?-exact["t0"].as_f64()?).abs();
    let tol=1e-7_f64.max(radius*1e-9);
    if !radius.is_finite()||radius<=0.||!centre.iter().chain(c.iter()).chain(r.iter()).all(|v|v.is_finite())||
        (span-std::f64::consts::TAU).abs()>1e-8||
        (c[0]-centre[0]).abs()>tol||(c[1]-centre[1]).abs()>tol||
        r.iter().any(|&v|(v-radius).abs()>tol){return None;}
    row["topology_id"].as_u64()
}

fn centre_mark(id:&str,view:ProjectionView,site:&serde_json::Value,binding:&serde_json::Value,projections:&[serde_json::Value])->Option<NativeCenterline>{
    use quiddity::kernel::{geom,hlr::View,measure};
    let point=serde_json::from_value::<[f64;3]>(site["axis_point_mm"].clone()).ok()?;
    let axis=serde_json::from_value::<[f64;3]>(site["axis_direction"].clone()).ok()?;
    let radius=site["axis_radius_mm"].as_f64()?;
    let (toward,up)=view.camera();
    if !point.iter().chain(axis.iter()).all(|v|v.is_finite())||!radius.is_finite()||radius<=0.||
        (geom::dot(axis,axis)-1.).abs()>1e-8||!measure::parallel(axis,toward){return None;}
    let centre=View::new(toward,up)?.map(point);
    let face_ids=serde_json::from_value::<Vec<u64>>(binding["face_topology_ids"].clone()).ok()?;
    let edges=binding["boundary_edge_topology_ids"].as_array()?;
    if !face_ids.contains(&site["site_face_topology_id"].as_u64()?){return None;}
    let mut rims=std::collections::BTreeSet::new();
    for row in binding["projection_candidates"].as_array()?{
        if let Some(edge)=circular_rim(row,view,centre,radius){
            if edges.iter().any(|v|v.as_u64()==Some(edge))&&projections.contains(row){rims.insert(edge);}
        }
    }
    if rims.is_empty(){return None;}
    // Centred on the original native axis; all matching full rims share that
    // projected centre. Keep their typed edge identities for traceability.
    Some(NativeCenterline{view,id:id.into(),face_ids,rim_ids:rims.into_iter().collect(),centre,radius,pitch_circle:false,axis_segment:None,axis_evidence:Vec::new(),section_only:false})
}

pub(crate) fn has_visible_native_centre(view:ProjectionView,candidate:&serde_json::Value)->bool{
    let Some(id)=candidate["record_id"].as_str()else{return false;};
    let binding=&candidate["binding"];
    let Some(rows)=binding["projection_candidates"].as_array()else{return false;};
    centre_mark(id,view,candidate,binding,rows).is_some()
}

/// Transform the two original native depth witnesses onto the certified bore
/// axis. This is drafting geometry only: no fitting or search for end planes.
fn depth_axis_mark(id:&str,view:ProjectionView,row:&serde_json::Value,binding:&serde_json::Value,projections:&[serde_json::Value],section:&serde_json::Value)->Option<NativeCenterline>{
    use quiddity::kernel::{geom,hlr::View};
    let point=serde_json::from_value::<[f64;3]>(row["axis_point_mm"].clone()).ok()?;
    let axis=serde_json::from_value::<[f64;3]>(row["axis_direction"].clone()).ok()?;
    let feet=serde_json::from_value::<[[f64;3];2]>(row["witnesses_mm"].clone()).ok()?;
    let nominal=row["nominal"].as_f64()?;
    let radius=row["axis_radius_mm"].as_f64()?;
    let (toward,up)=view.camera();
    if !point.iter().chain(axis.iter()).chain(feet.iter().flatten()).all(|v|v.is_finite())||
        !radius.is_finite()||radius<=0.||!nominal.is_finite()||nominal<=0.||
        (geom::dot(axis,axis)-1.).abs()>1e-8||geom::dot(axis,toward).abs()>1e-8{return None;}
    let t=feet.map(|p|geom::dot(geom::sub(p,point),axis));
    let tol=1e-7_f64.max(nominal*1e-9);
    let measured=(t[1]-t[0]).abs();
    if !crate::native_pmi::depth_nominal_agrees(measured,nominal){return None;}
    let world=t.map(|station|geom::add(point,geom::scale(axis,station)));
    let section_only=!section.is_null();
    if section_only{
        let origin=serde_json::from_value::<[f64;3]>(section["origin_mm"].clone()).ok()?;
        let normal=serde_json::from_value::<[f64;3]>(section["normal"].clone()).ok()?;
        if !origin.iter().chain(normal.iter()).all(|v|v.is_finite())||(geom::dot(normal,normal)-1.).abs()>1e-8||
            (geom::dot(normal,toward)+1.).abs()>1e-8||
            world.iter().any(|&p|geom::dot(geom::sub(p,origin),normal).abs()>tol){return None;}
    }
    let camera=View::new(toward,up)?;
    let segment=world.map(|p|camera.map(p));
    if segment.iter().flatten().any(|v|!v.is_finite())||
        ((segment[1][0]-segment[0][0]).hypot(segment[1][1]-segment[0][1])-measured).abs()>tol{return None;}
    let face_ids=serde_json::from_value::<Vec<u64>>(binding["face_topology_ids"].clone()).ok()?;
    let placed=serde_json::from_value::<std::collections::BTreeSet<u64>>(row["stage_face_topology_ids"].clone()).ok()?;
    if face_ids.is_empty()||placed!=face_ids.iter().copied().collect::<std::collections::BTreeSet<_>>(){return None;}
    let edges=binding["boundary_edge_topology_ids"].as_array()?;
    let cut=section["cut_face_topology_ids"].as_array();
    let mut evidence=Vec::new();
    for p in binding["projection_candidates"].as_array()?{
        if p["view"].as_str()!=Some(view.label())||p["hidden"]!=false||p["exact"].is_null()||!projections.contains(p){continue;}
        let Some(source)=p["topology_id"].as_u64()else{continue};
        let bound=if section_only{
            p["source_kind"]=="face"&&p["line_class"]=="VisibleSharp"&&face_ids.contains(&source)&&
                cut.is_some_and(|a|a.iter().any(|v|v.as_u64()==Some(source)))
        }else{
            (p["source_kind"]=="face"&&face_ids.contains(&source))||
                (p["source_kind"]=="edge"&&edges.iter().any(|v|v.as_u64()==Some(source)))
        };
        if bound{evidence.push(p.clone());}
    }
    if evidence.is_empty(){return None;}
    Some(NativeCenterline{view,id:id.into(),face_ids,rim_ids:Vec::new(),
        centre:[(segment[0][0]+segment[1][0])*0.5,(segment[0][1]+segment[1][1])*0.5],
        radius,pitch_circle:false,axis_segment:Some(segment),axis_evidence:evidence,section_only})
}

/// Reuse the native placement certificates (including grouped members).
/// Unplaced requirements do not produce speculative decoration.
pub(crate) fn native_centerlines(inventory:&serde_json::Value)->Result<Vec<NativeCenterline>,String>{
    use quiddity::kernel::hlr::View;
    // Perform all existing requirement, count, member and face checks first.
    let dimensions=native_dimensions(inventory)?;
    let rows=inventory["native_pmi_placement"].as_array().ok_or("原版 PMI 布局缺失")?;
    let projections=inventory["projection_index"].as_array().ok_or("精确投影索引缺失")?;
    let mut result:Vec<NativeCenterline>=Vec::new();
    for (index,row) in rows.iter().enumerate(){
        let Some(id)=row["requirement_id"].as_str()else{continue};
        let Some(dimension)=dimensions.iter().find(|d|d.id==id)else{continue};
        let view=dimension.view;
        let link=&inventory["requirement_links"][index];
        let mut marks=Vec::new();
        match row["status"].as_str(){
            Some("native_depth_placed"|"native_anchored_depth_placed")=>{
                if let Some(mark)=depth_axis_mark(id,view,row,&link["native_stage_binding"],projections,&inventory["section_context"]){marks.push(mark);}
            },
            Some("native_group_depth_placed")=>{
                let bindings=link["native_counted_members"].as_array().ok_or("原版计数孔深成员缺失")?;
                let proofs=row["members"].as_array().ok_or("原版计数孔深证据缺失")?;
                for (member,proof) in bindings.iter().zip(proofs){
                    let source=member["record_id"].as_str().ok_or("原版计数孔深成员身份缺失")?;
                    if let Some(mark)=depth_axis_mark(source,view,proof,&member["native_stage_binding"],projections,&inventory["section_context"]){marks.push(mark);}
                }
            },
            Some("native_group_depth_callout_placed")=>{
                let sites=row["mouth_sites"].as_array().ok_or("原版计数孔深孔口缺失")?;
                for site in sites{
                    let candidate=&site["centre_candidate"];
                    let source=site["record_id"].as_str().ok_or("原版计数孔深成员身份缺失")?;
                    if let Some(mark)=centre_mark(source,view,candidate,&candidate["binding"],projections){marks.push(mark);}
                }
            },
            Some("native_diameter_placed") if row["placement_family"]=="hole"=>{
                if let Some(mark)=centre_mark(id,view,row,&link["native_stage_binding"],projections){
                    if crate::native_pmi::hole_diameter_agrees(mark.radius*2.,row["nominal"].as_f64().unwrap_or(f64::NAN)){marks.push(mark);}
                }
            },
            Some("native_group_diameter_placed"|"native_bolt_circle_placed")=>{
                let members=link["native_group_members"].as_array().ok_or("原版阵列成员缺失")?;
                let sites=row["member_sites"].as_array().ok_or("原版阵列孔口缺失")?;
                for (member,site) in members.iter().zip(sites){
                    let record=member["record_id"].as_str().unwrap_or("");
                    if record.is_empty(){continue;}
                    if let Some(mark)=centre_mark(record,view,site,&member["binding"],projections){
                        if row["status"]=="native_bolt_circle_placed"||
                            crate::native_pmi::hole_diameter_agrees(mark.radius*2.,row["nominal"].as_f64().unwrap_or(f64::NAN)){marks.push(mark);}
                    }
                }
                if row["status"]=="native_bolt_circle_placed"&&marks.len()==members.len(){
                    let source=serde_json::from_value::<[f64;3]>(row["centre_source_mm"].clone()).map_err(|e|e.to_string())?;
                    let (toward,up)=view.camera();
                    let centre=View::new(toward,up).ok_or("分布圆相机无效")?.map(source);
                    let radius=row["nominal"].as_f64().unwrap_or(0.)*0.5;
                    // Original Quiddity PCD is rounded to two decimal places;
                    // check its projected member centres, never refit the PCD.
                    if radius.is_finite()&&radius>0.&&centre.iter().all(|v|v.is_finite())&&
                        marks.iter().all(|m|((m.centre[0]-centre[0]).hypot(m.centre[1]-centre[1])-radius).abs()<=0.0026){
                        let rim_ids=marks.iter().flat_map(|m|m.rim_ids.iter().copied()).collect::<std::collections::BTreeSet<_>>().into_iter().collect();
                        marks.push(NativeCenterline{view,id:id.into(),face_ids:dimension.face_ids.clone(),rim_ids,centre,radius,pitch_circle:true,axis_segment:None,axis_evidence:Vec::new(),section_only:false});
                    }
                }
            },
            _=>{},
        }
        for mark in marks{
            if !result.iter().any(|other|other.view==mark.view&&other.pitch_circle==mark.pitch_circle&&other.axis_segment==mark.axis_segment&&other.face_ids==mark.face_ids&&other.rim_ids==mark.rim_ids){result.push(mark);}
        }
    }
    if inventory["section_context"].is_null(){
        for candidate in inventory["native_hole_center_candidates"].as_array().into_iter().flatten(){
            let Some(id)=candidate["record_id"].as_str().filter(|id|!id.is_empty())else{continue;};
            for view in ProjectionView::ORTHOGRAPHIC{
                if let Some(mark)=centre_mark(id,view,candidate,&candidate["binding"],projections){
                    if !result.iter().any(|other|other.view==mark.view&&!other.pitch_circle&&other.axis_segment.is_none()&&other.face_ids==mark.face_ids&&other.rim_ids==mark.rim_ids){result.push(mark);}
                }
            }
        }
    }
    Ok(result)
}

fn validate_explicit_depth_measurement(row:&serde_json::Value,req:&serde_json::Value,link:&serde_json::Value)->Result<(std::collections::BTreeSet<u64>,[f64;3]),String>{
    use quiddity::kernel::geom;
    let stage=serde_json::from_value::<std::collections::BTreeSet<u64>>(link["native_stage_binding"]["face_topology_ids"].clone()).map_err(|e|format!("原版深度阶段面无效：{e}"))?;
    let actual=serde_json::from_value::<Vec<u64>>(row["face_topology_ids"].clone()).map_err(|e|format!("原版深度面无效：{e}"))?;
    let ends=link["native_explicit_depth_ends"].as_array().filter(|a|a.len()==2).ok_or("原版深度端点缺失")?;
    let feet=serde_json::from_value::<[[f64;3];2]>(row["witnesses_mm"].clone()).map_err(|e|format!("原版深度测量点无效：{e}"))?;
    let axis=serde_json::from_value::<[f64;3]>(row["axis_direction"].clone()).map_err(|e|format!("原版深度轴线无效：{e}"))?;
    let nominal=req["nominal"].as_f64().ok_or("原版深度数值缺失")?;
    let from_station=ends[0]["station"].as_f64().ok_or("原版深度起点站位缺失")?;
    let to_station=ends[1]["station"].as_f64().ok_or("原版深度终点站位缺失")?;
    let actual_span=(to_station-from_station).abs();
    let tol=1e-7_f64.max(nominal.abs()*1e-9);
    if stage.is_empty()||actual.len()!=stage.len()||actual.iter().any(|f|!stage.contains(f))||actual.iter().copied().collect::<std::collections::BTreeSet<_>>()!=stage||
        row["stage_face_topology_ids"]!=row["face_topology_ids"]||row["native_explicit_depth_ends"]!=link["native_explicit_depth_ends"]||
        link["requirement_id"]!=req["id"]||row["requirement_id"]!=req["id"]||row["role"]!=link["links"]["role"]||row["nominal"]!=req["nominal"]||
        row["record_id"]!=link["native_stage_binding"]["record_id"]||row["record_id"].as_str().is_none_or(str::is_empty)||
        feet.iter().flatten().chain(axis.iter()).any(|v|!v.is_finite())||(geom::dot(axis,axis)-1.).abs()>1e-8||
        !crate::native_pmi::depth_nominal_agrees(actual_span,nominal)||(geom::dot(geom::sub(feet[1],feet[0]),axis).abs()-actual_span).abs()>tol||
        !row["native_measured_mm"].as_f64().is_some_and(|n|n.is_finite()&&(n-actual_span).abs()<=tol){return Err("原版深度端点、阶段或测量身份不一致".into());}
    Ok((stage,axis))
}

pub(crate) fn native_dimensions(inventory:&serde_json::Value)->Result<Vec<NativeDimension>,String>{
    let rows=inventory["native_pmi_placement"].as_array().ok_or("原版 PMI 布局结果缺失")?;
    let required=inventory["required"].as_array().ok_or("原版尺寸要求缺失")?;
    if rows.len()!=required.len(){return Err("原版 PMI 布局结果数不一致".into());}
    let mut dimensions=Vec::new();
    let mut seen=std::collections::BTreeSet::new();
    for (index,(row,req)) in rows.iter().zip(required).enumerate(){
        let id=row["requirement_id"].as_str().ok_or("PMI 要求 ID 缺失")?;
        if id.is_empty()||!seen.insert(id)||req["id"].as_str()!=Some(id){return Err("PMI 与原版要求身份重复或不一致".into());}
        if row["status"]=="unplaced"{continue;}
        if !crate::native_pmi::is_placed(row)||row["nominal"]!=req["nominal"]{
            return Err("原版 PMI 状态或名义值不一致".into());
        }
        if !req["nominal"].as_f64().is_some_and(|n|n.is_finite()&&n>0.){return Err("原版 PMI 名义值无效".into());}
        let view=ProjectionView::ORTHOGRAPHIC.into_iter().find(|v|row["view"].as_str()==Some(v.label())).ok_or("原版 PMI 视图不支持")?;
        let text=row["text"].as_str().filter(|t|!t.is_empty()).ok_or("原版 PMI 文字缺失")?;
        let face_ids=serde_json::from_value::<Vec<u64>>(row["face_topology_ids"].clone()).map_err(|e|format!("原版 PMI 面引用无效：{e}"))?;
        let actual=face_ids.iter().copied().collect::<std::collections::BTreeSet<_>>();
        if actual.len()!=face_ids.len()||actual.is_empty(){return Err("原版 PMI 面引用重复或缺失".into());}
        let section_only=!inventory["section_context"].is_null();
        if section_only&&(!matches!(row["status"].as_str(),Some("native_depth_placed"|"native_anchored_depth_placed"|"native_group_depth_placed"))||row["section_bound"]!=true||inventory["section_context"]["view"].as_str()!=Some(view.label())){
            return Err("剖视图 PMI 与剖切身份不一致".into());
        }
        if !section_only&&row["section_bound"]==true{return Err("剖视标注不能绑定普通视图".into());}
        if matches!(row["status"].as_str(),Some("native_group_depth_placed"|"native_group_depth_callout_placed"|"native_group_cone_placed")){
            let link=&inventory["requirement_links"][index];
            let bindings=link["native_counted_members"].as_array().ok_or("原版计数尺寸成员缺失")?;
            let proofs=row["members"].as_array().ok_or("原版计数尺寸证据缺失")?;
            let covers=req["covers"].as_array().ok_or("原版计数尺寸覆盖缺失")?;
            let mouth=row["status"]=="native_group_depth_callout_placed";
            let depth=mouth||row["status"]=="native_group_depth_placed";
            if bindings.len()<2||bindings.len()!=proofs.len()||bindings.len()!=covers.len()||req["count"].as_u64()!=Some(bindings.len() as u64)||
                row["count"]!=req["count"]||row["role"]!=link["links"]["role"]||link["requirement_id"].as_str()!=Some(id){return Err("原版计数尺寸数量、角色或要求身份不一致".into());}
            let mut verified_faces=std::collections::BTreeSet::new();
            let mut verified_features=std::collections::BTreeSet::new();
            let mut verified_records=std::collections::BTreeSet::new();
            for (member_index,(member,proof)) in bindings.iter().zip(proofs).enumerate(){
                let feature=member["feature"].as_str().filter(|s|!s.is_empty()).ok_or("原版计数尺寸成员身份缺失")?;
                let record=member["record_id"].as_str().filter(|s|!s.is_empty()).ok_or("原版计数尺寸识别记录缺失")?;
                if !verified_features.insert(feature)||!verified_records.insert(record)||!covers.iter().any(|v|v.as_str()==Some(feature))||
                    proof["feature"].as_str()!=Some(feature)||(!mouth&&proof["view"]!=row["view"])||proof["record_id"].as_str()!=Some(record)||proof["nominal"]!=row["nominal"]||proof["role"]!=row["role"]||
                    (depth&&(member["mode"]!="depth"||proof["status"]!=(if mouth{"native_depth_measurement"}else{"native_anchored_depth_placed"})))||(!depth&&(member["mode"]!="cone"||!matches!(proof["status"].as_str(),Some("native_countersink_placed"|"native_mouth_chamfer_placed")))){
                    return Err("原版计数尺寸成员或视图证据不完整".into());
                }
                // Reuse the same paper-space certificate checks as standalone
                // depth and cone dimensions, including section and rim proofs.
                let mut member_req=req.clone();
                member_req["count"]=serde_json::json!(1);
                member_req["covers"]=serde_json::json!([feature]);
                if mouth{
                    use quiddity::kernel::geom;
                    let (faces,axis)=validate_explicit_depth_measurement(proof,&member_req,member)?;
                    let sites=row["mouth_sites"].as_array().filter(|a|a.len()==bindings.len()).ok_or("原版计数孔深起始孔口缺失")?;
                    let site=&sites[member_index];
                    let candidate=&site["centre_candidate"];
                    let point=serde_json::from_value::<[f64;3]>(site["site_mm"].clone()).map_err(|e|e.to_string())?;
                    let start=serde_json::from_value::<[f64;3]>(member["native_depth_start_source_mm"].clone()).map_err(|e|e.to_string())?;
                    let axis_point=serde_json::from_value::<[f64;3]>(proof["axis_point_mm"].clone()).map_err(|e|e.to_string())?;
                    let radius=proof["axis_radius_mm"].as_f64().ok_or("原版孔深孔口半径缺失")?;
                    let tol=1e-7_f64.max(req["nominal"].as_f64().unwrap_or(0.).abs()*1e-9);
                    if !radius.is_finite()||radius<=0.||site["feature"].as_str()!=Some(feature)||site["record_id"].as_str()!=Some(record)||candidate["record_id"].as_str()!=Some(record)||
                        candidate["binding"]!=member["native_stage_binding"]||candidate["axis_point_mm"]!=proof["axis_point_mm"]||candidate["axis_direction"]!=proof["axis_direction"]||candidate["axis_radius_mm"]!=proof["axis_radius_mm"]||
                        site["start_station"]!=member["native_explicit_depth_ends"][0]["station"]||point.iter().chain(start.iter()).chain(axis_point.iter()).any(|v|!v.is_finite())||
                        geom::dot(geom::sub(point,start),axis).abs()>tol||(geom::norm(geom::cross(geom::sub(point,axis_point),axis))-radius).abs()>tol||!has_visible_native_centre(view,candidate){return Err("原版计数孔深引线未绑定实际起始圆边".into());}
                    if faces.iter().any(|&f|!verified_faces.insert(f)){return Err("原版计数孔深面重复".into());}
                    continue;
                }
                let single=serde_json::json!({"required":[member_req],"native_pmi_placement":[proof],"requirement_links":[member],"native_pmi_placed_count":1,"section_context":inventory["section_context"]});
                let accepted=native_dimensions(&single)?;
                let [accepted]=accepted.as_slice()else{return Err("原版计数尺寸成员未通过单项校验".into());};
                if accepted.face_ids.iter().any(|&f|!verified_faces.insert(f)){return Err("原版计数尺寸成员的实体面重复".into());}
            }
            if verified_faces!=actual{return Err("原版计数尺寸总面关联不一致".into());}
        }else if row["status"]=="native_pattern_centre_placed"{
            use quiddity::kernel::geom;
            let link=&inventory["requirement_links"][index];
            let binding=&link["native_pattern_centre_binding"];
            let members=binding["members"].as_array().ok_or("原版阵列中心成员缺失")?;
            let covers=req["covers"].as_array().ok_or("原版阵列中心覆盖缺失")?;
            let centre=serde_json::from_value::<[f64;3]>(binding["centre_source_mm"].clone()).map_err(|e|e.to_string())?;
            let axis=serde_json::from_value::<[f64;3]>(binding["axis_direction"].clone()).map_err(|e|e.to_string())?;
            let witnesses=serde_json::from_value::<[[f64;3];2]>(row["witnesses_mm"].clone()).map_err(|e|e.to_string())?;
            let nominal=req["nominal"].as_f64().ok_or("原版阵列中心距离缺失")?;
            let from=serde_json::from_value::<Vec<u64>>(binding["from"]["face_topology_ids"].clone()).map_err(|e|e.to_string())?;
            let to=serde_json::from_value::<Vec<u64>>(binding["to"]["face_topology_ids"].clone()).map_err(|e|e.to_string())?;
            let expected=from.iter().chain(&to).copied().collect::<std::collections::BTreeSet<_>>();
            let feature_ids=members.iter().map(|m|m["feature"].as_str()).collect::<Option<std::collections::BTreeSet<_>>>().ok_or("原版阵列中心成员身份缺失")?;
            let record_ids=members.iter().map(|m|m["record_id"].as_str()).collect::<Option<std::collections::BTreeSet<_>>>().ok_or("原版阵列中心记录身份缺失")?;
            if req["pattern"]!="centre"||req["count"]!=1||link["requirement_id"].as_str()!=Some(id)||binding["pattern_id"]!=row["pattern_id"]||binding["pattern_record_id"]!=row["pattern_record_id"]||
                binding["pattern_record_id"].as_str().is_none_or(str::is_empty)||!matches!(binding["family"].as_str(),Some("RectGrid"|"RectangularHoleSet"|"BoltCircle"))||
                row["centre_source_mm"]!=binding["centre_source_mm"]||row["members"]!=binding["members"]||members.len()<2||feature_ids.len()!=members.len()||record_ids.len()!=members.len()||covers.len()!=members.len()||
                covers.iter().any(|v|!v.as_str().is_some_and(|s|feature_ids.contains(s)))||expected!=actual||centre.iter().chain(axis.iter()).chain(witnesses.iter().flatten()).any(|v|!v.is_finite())||
                !quiddity::kernel::measure::parallel(axis,view.camera().0)||geom::norm(geom::sub(witnesses[1],centre))>1e-7_f64.max(nominal.abs()*1e-9)||
                !row["native_measured_mm"].as_f64().is_some_and(|n|n.is_finite()&&(n-nominal).abs()<=1e-7_f64.max(nominal.abs()*1e-9))||
                !link["nominal_consistent_views"].as_array().is_some_and(|a|a.iter().any(|v|v.as_str()==Some(view.label())))||
                !members.iter().all(|m|m["record_id"]==m["centre_candidate"]["record_id"]&&has_visible_native_centre(view,&m["centre_candidate"]))||
                !inventory["native_pattern_origins"].as_array().is_some_and(|a|a.iter().any(|o|o["feature"]==binding["pattern_id"]&&o["point_source_mm"]==binding["centre_source_mm"]&&o["binding"]==binding["to"])){
                return Err("原版阵列中心、成员、基准或可见投影不一致".into());
            }
        }else if row["status"]=="native_tangent_location_placed"{
            use quiddity::kernel::geom;
            let link=&inventory["requirement_links"][index];
            let witnesses=serde_json::from_value::<[[f64;3];2]>(row["witnesses_mm"].clone()).map_err(|e|e.to_string())?;
            let tangent_points=serde_json::from_value::<[Option<[f64;3]>;2]>(row["tangent_points_mm"].clone()).map_err(|e|e.to_string())?;
            let from=serde_json::from_value::<Vec<u64>>(link["links"]["from"]["face_topology_ids"].clone()).map_err(|e|e.to_string())?;
            let to=serde_json::from_value::<Vec<u64>>(link["links"]["to"]["face_topology_ids"].clone()).map_err(|e|e.to_string())?;
            let nominal=req["nominal"].as_f64().ok_or("原版切点尺寸数值缺失")?;
            let tol=1e-7_f64.max(nominal.abs()*1e-9);
            if req["count"]!=1||!req["pattern"].is_null()||link["requirement_id"].as_str()!=Some(id)||actual!=from.iter().chain(&to).copied().collect::<std::collections::BTreeSet<_>>()||
                tangent_points.iter().all(Option::is_none)||witnesses.iter().flatten().any(|v|!v.is_finite())||!row["native_measured_mm"].as_f64().is_some_and(|n|n.is_finite()&&(n-nominal).abs()<=tol)||
                !link["nominal_consistent_views"].as_array().is_some_and(|a|a.iter().any(|v|v.as_str()==Some(view.label()))){return Err("原版切点尺寸测量或关联不一致".into());}
            for (side,key) in ["from_support","to_support"].into_iter().enumerate(){
                let support=&link["links"][key];
                let tangent=&support["tangent"];
                if let Some(point)=tangent_points[side]{
                    if tangent["point_source_mm"]!=serde_json::json!(point)||point.iter().any(|v|!v.is_finite())||geom::norm(geom::sub(witnesses[side],point))>tol||
                        !tangent["face"]["projection_candidates"].as_array().is_some_and(|rows|rows.iter().any(|r|r["hidden"]==false&&r["view"].as_str()==Some(view.label())&&!r["exact"].is_null())){return Err("原版切点来源或可见投影不一致".into());}
                }else if !tangent.is_null()||support["plane"]!=true{return Err("原版切点尺寸平面来源缺失".into());}
            }
        }else if row["status"]=="native_linear_placed"{
            if face_ids.len()!=2{return Err("原版 PMI 线性面引用数量不符".into());}
            if !row["support_face_topology_ids"].is_null(){
                let link=&inventory["requirement_links"][index];
                let supports=serde_json::from_value::<[Vec<u64>;2]>(row["support_face_topology_ids"].clone()).map_err(|e|format!("原版共面尺寸关联无效：{e}"))?;
                if link["requirement_id"].as_str()!=Some(id)||row["face_topology_ids"]!=row["witness_face_topology_ids"]||
                    !["from","to"].into_iter().enumerate().all(|(side,key)|{
                        let expected=serde_json::from_value::<std::collections::BTreeSet<u64>>(link["links"][key]["face_topology_ids"].clone()).ok();
                        let actual=supports[side].iter().copied().collect::<std::collections::BTreeSet<_>>();
                        expected.as_ref()==Some(&actual)&&actual.len()==supports[side].len()&&actual.contains(&face_ids[side])
                    })||!link["nominal_consistent_views"].as_array().is_some_and(|a|a.iter().any(|v|v.as_str()==Some(view.label()))){
                    return Err("原版共面尺寸实测面、支持组或视图不一致".into());
                }
            }
        }else if row["status"]=="native_pattern_pitch_placed"{
            let link=&inventory["requirement_links"][index];
            let binding=&link["native_pitch_binding"];
            let from=binding["from"]["face_topology_ids"].as_array().ok_or("原版节距起点缺失")?;
            let to=binding["to"]["face_topology_ids"].as_array().ok_or("原版节距终点缺失")?;
            let members=binding["members"].as_object().ok_or("原版节距成员缺失")?;
            let covers=req["covers"].as_array().ok_or("原版节距覆盖缺失")?;
            let intervals=row["intervals"].as_u64().filter(|v|*v>0).ok_or("原版节距间隔数缺失")?;
            let witnesses=serde_json::from_value::<[[f64;3];2]>(row["witnesses_mm"].clone()).map_err(|e|format!("原版节距测量点无效：{e}"))?;
            let from_feature=binding["from_feature"].as_str().ok_or("原版节距起点成员缺失")?;
            let to_feature=binding["to_feature"].as_str().ok_or("原版节距终点成员缺失")?;
            if face_ids.len()!=2||from.len()!=1||to.len()!=1||from[0].as_u64()!=Some(face_ids[0])||to[0].as_u64()!=Some(face_ids[1])||
                from_feature==to_feature||!members.contains_key(from_feature)||!members.contains_key(to_feature)||
                members.len()!=covers.len()||covers.iter().filter_map(|v|v.as_str()).collect::<std::collections::BTreeSet<_>>().len()!=members.len()||
                covers.iter().any(|v|!v.as_str().is_some_and(|id|members.contains_key(id)))||
                members.values().any(|v|v.as_str().is_none_or(str::is_empty))||
                members.values().filter_map(|v|v.as_str()).collect::<std::collections::BTreeSet<_>>().len()!=members.len()||
                row["pattern_record_id"]!=binding["pattern_record_id"]||row["pattern_record_id"].as_str().is_none_or(str::is_empty)||
                row["pattern_id"]!=binding["pattern_id"]||row["pattern_id"].as_str().is_none_or(str::is_empty)||
                intervals>=members.len() as u64||binding["intervals"]!=row["intervals"]||
                req["pattern"]["pitch"]["intervals"]!=row["intervals"]||
                link["requirement_id"].as_str()!=Some(id)||row["witness_face_topology_ids"]!=row["face_topology_ids"]||
                witnesses.iter().flatten().any(|v|!v.is_finite())||
                !link["nominal_consistent_views"].as_array().is_some_and(|a|a.iter().any(|v|v.as_str()==Some(view.label()))){
                return Err("原版节距间隔数、成员或测量点身份不一致".into());
            }
        }else if matches!(row["status"].as_str(),Some("native_countersink_placed"|"native_mouth_chamfer_placed")){
            let link=&inventory["requirement_links"][index];
            let binding=&link["native_cone_binding"];
            let rim=row["rim_edge_topology_id"].as_u64().ok_or("原版沉头孔大端边缺失")?;
            let expected=serde_json::from_value::<Vec<u64>>(binding["binding"]["face_topology_ids"].clone()).map_err(|e|format!("原版沉头孔锥面无效：{e}"))?;
            let point=serde_json::from_value::<[f64;3]>(row["site_mm"].clone()).map_err(|e|format!("原版沉头孔标注位置无效：{e}"))?;
            let (quantity,key)=match row["role"].as_str(){
                Some("countersink.diameter")=>("major_rim_diameter_mm","major_diameter"),
                Some("countersink.angle")=>("included_cone_angle_deg","included_angle"),
                Some("mouth_chamfer.size"|"far_mouth_chamfer.size")=>("radial_setback_mm","size"),
                Some("mouth_chamfer.angle"|"far_mouth_chamfer.angle")=>("angle_to_exterior_plane_deg","angle"),
                _=>return Err("原版沉头孔标注角色无效".into()),
            };
            if (row["status"]=="native_mouth_chamfer_placed")!=matches!(quantity,"radial_setback_mm"|"angle_to_exterior_plane_deg"){
                return Err("原版孔口锥面标注类别与尺寸语义不一致".into());
            }
            if face_ids.len()!=1||face_ids!=expected||link["requirement_id"].as_str()!=Some(id)||
                row["role"]!=link["links"]["role"]||row["quantity"]!=quantity||binding["quantity"]!=quantity||
                row["record_id"]!=binding["record_id"]||row["record_id"].as_str().is_none_or(str::is_empty)||
                !binding["native_payload"][key].as_f64().zip(req["nominal"].as_f64()).is_some_and(|(v,n)|v.is_finite()&&n.is_finite()&&(v-n).abs()<=1e-7_f64.max(n.abs()*1e-9))||point.iter().any(|v|!v.is_finite())||
                !binding["binding"]["boundary_edge_topology_ids"].as_array().is_some_and(|a|a.iter().any(|v|v.as_u64()==Some(rim))){
                return Err("原版沉头孔尺寸、锥面或大端边身份不一致".into());
            }
            let projection=binding["binding"]["projection_candidates"].as_array().ok_or("原版沉头孔投影引用缺失")?;
            let matching=projection.iter().filter(|p|p["source_kind"]=="edge"&&p["topology_id"].as_u64()==Some(rim)&&p["view"].as_str()==Some(view.label())).collect::<Vec<_>>();
            if matching.is_empty()||matching.iter().any(|p|p["hidden"]!=false||p["exact"]["type"]!="conic"){
                return Err("原版沉头孔大端边投影不可见或不精确".into());
            }
        }else if row["status"]=="native_axis_location_placed"{
            let link=&inventory["requirement_links"][index];
            let binding=&link["native_axis_location_binding"];
            let from=binding["from"]["face_topology_ids"].as_array().ok_or("孔轴线位置基准面缺失")?;
            let to=binding["to"]["face_topology_ids"].as_array().ok_or("孔轴线位置孔壁缺失")?;
            let witnesses=serde_json::from_value::<[[f64;3];2]>(row["witnesses_mm"].clone()).map_err(|e|format!("孔轴位置测量点无效：{e}"))?;
            if from.len()!=1||to.len()!=1||face_ids.len()!=2||
                from[0].as_u64()!=Some(face_ids[0])||to[0].as_u64()!=Some(face_ids[1])||
                binding["record_id"].as_str().is_none_or(str::is_empty)||link["requirement_id"].as_str()!=Some(id)||
                row["witness_face_topology_ids"]!=row["face_topology_ids"]||
                witnesses.iter().flatten().any(|v|!v.is_finite())||
                !link["nominal_consistent_views"].as_array().is_some_and(|a|a.iter().any(|v|v.as_str()==Some(view.label()))){
                return Err("原版孔轴位置基准、测量点或孔壁身份不一致".into());
            }
            if req["pattern"]=="first_member"{
                let first=&binding["first_member"];
                let members=first["members"].as_object().ok_or("原版直线阵列成员缺失")?;
                let covers=req["covers"].as_array().ok_or("原版直线阵列覆盖缺失")?;
                let feature=first["feature"].as_str().ok_or("原版首成员身份缺失")?;
                if row["first_member"]!=*first||first["pattern_id"].as_str().is_none_or(str::is_empty)||
                    first["pattern_record_id"].as_str().is_none_or(str::is_empty)||
                    members.len()<2||members.len()!=covers.len()||
                    covers.iter().filter_map(|v|v.as_str()).collect::<std::collections::BTreeSet<_>>().len()!=members.len()||
                    covers.iter().any(|v|!v.as_str().is_some_and(|id|members.contains_key(id)))||
                    members.values().filter_map(|v|v.as_str()).collect::<std::collections::BTreeSet<_>>().len()!=members.len()||
                    members.values().any(|v|v.as_str().is_none_or(str::is_empty))||
                    members.get(feature)!=Some(&binding["record_id"])||link["links"]["to_feature"].as_str()!=Some(feature){
                    return Err("原版直线阵列首成员、覆盖或记录身份不一致".into());
                }
            }else if !req["pattern"].is_null()||!row["first_member"].is_null()||!binding["first_member"].is_null(){
                return Err("非首成员尺寸携带阵列身份".into());
            }
        }else if row["status"]=="native_anchored_depth_placed"{
            let link=&inventory["requirement_links"][index];
            let (stage,axis)=validate_explicit_depth_measurement(row,req,link)?;
            let ends=link["native_explicit_depth_ends"].as_array().filter(|a|a.len()==2).ok_or("原版深度端点缺失")?;
            if stage!=actual||quiddity::kernel::geom::dot(axis,view.camera().0).abs()>1e-8{
                return Err("原版深度端点、阶段或测量身份不一致".into());
            }
            for end in ends{
                let anchor=&end["anchor"];
                let candidates=match anchor["kind"].as_str(){
                    Some("edges")=>&anchor["projection_candidates"],
                    Some("faces"|"axis_point")=>&anchor["binding"]["projection_candidates"],
                    _=>return Err("原版深度端点类型无效".into()),
                };
                if !candidates.as_array().is_some_and(|rows|rows.iter().any(|r|r["hidden"]==false&&r["view"].as_str()==Some(view.label())&&(anchor["kind"]!="edges"||!r["exact"].is_null()))){return Err("原版深度端点投影视图不可见".into());}
            }
            if section_only{
                let cut=serde_json::from_value::<std::collections::BTreeSet<u64>>(inventory["section_context"]["cut_face_topology_ids"].clone()).map_err(|e|format!("剖切来源无效：{e}"))?;
                if cut.is_disjoint(&stage)||!ends.iter().all(|end|{
                    let anchor=&end["anchor"];
                    anchor["kind"]!="faces"||anchor["binding"]["face_topology_ids"].as_array().is_some_and(|ids|ids.iter().any(|id|id.as_u64().is_some_and(|id|cut.contains(&id))))
                }){return Err("原版深度阶段或端面未被当前剖切面切中".into());}
            }
        }else if row["status"]=="native_depth_placed"{
            let link=&inventory["requirement_links"][index];
            let ends=&link["native_depth_end_binding"];
            let a=ends["from"]["face_topology_ids"][0].as_u64().ok_or("原版深度起点缺失")?;
            let b=ends["to"]["face_topology_ids"][0].as_u64().ok_or("原版深度终点缺失")?;
            let stage=serde_json::from_value::<std::collections::BTreeSet<u64>>(link["native_stage_binding"]["face_topology_ids"].clone()).map_err(|e|format!("原版深度阶段失效：{e}"))?;
            let placed_stage=serde_json::from_value::<std::collections::BTreeSet<u64>>(row["stage_face_topology_ids"].clone()).map_err(|e|format!("原版深度阶段失效：{e}"))?;
            if section_only{
                let cut=serde_json::from_value::<std::collections::BTreeSet<u64>>(inventory["section_context"]["cut_face_topology_ids"].clone()).map_err(|e|format!("剖切来源无效：{e}"))?;
                if !cut.contains(&a)||!cut.contains(&b)||cut.is_disjoint(&stage){return Err("剖视 PMI 起止面或孔壁未被原版切中".into());}
            }
            if face_ids!=[a,b]||stage.is_empty()||stage!=placed_stage||row["role"]!=link["links"]["role"]||link["requirement_id"].as_str()!=Some(id)||
                row["record_id"].as_str().is_none_or(str::is_empty)||row["record_id"]!=link["native_stage_binding"]["record_id"]{
                return Err("原版深度起止面或阶段身份不一致".into());
            }
        }else if row["status"]=="native_group_diameter_placed"||row["status"]=="native_bolt_circle_placed"{
            let bolt_circle=row["status"]=="native_bolt_circle_placed";
            let link=&inventory["requirement_links"][index];
            let members=link["native_group_members"].as_array().ok_or("原版计数孔成员缺失")?;
            let sites=row["member_sites"].as_array().ok_or("原版计数孔口位置缺失")?;
            let covers=req["covers"].as_array().ok_or("原版计数孔覆盖身份缺失")?;
            if members.len()<2||members.len()!=sites.len()||members.len()!=covers.len()||
                row["count"]!=req["count"]||row["count"].as_u64()!=Some(if bolt_circle{1}else{members.len() as u64})||
                link["requirement_id"].as_str()!=Some(id)||(bolt_circle!=(row["role"]=="bolt_circle.diameter"))||row["role"].as_str().is_none_or(str::is_empty)||row["role"]!=link["links"]["role"]{
                return Err("原版计数孔数量或要求不一致".into());
            }
            if bolt_circle{
                let bolt=&link["native_bolt_circle_binding"];
                let centre=serde_json::from_value::<[f64;3]>(row["centre_source_mm"].clone()).map_err(|e|format!("原版分布圆中心无效：{e}"))?;
                let record_ids=members.iter().map(|m|m["record_id"].as_str()).collect::<Option<std::collections::BTreeSet<_>>>().ok_or("原版圆阵列成员身份缺失")?;
                let expected_ids=bolt["member_record_ids"].as_array().ok_or("原版圆阵列成员身份缺失")?;
                if members.len()<3||row["pattern_id"]!=bolt["pattern_id"]||row["pattern_record_id"]!=bolt["record_id"]||
                    row["centre_source_mm"]!=bolt["centre_source_mm"]||centre.iter().any(|v|!v.is_finite())||
                    row["nominal"]!=bolt["diameter_mm"]||!text.starts_with("PCD ")||
                    expected_ids.len()!=record_ids.len()||expected_ids.iter().filter_map(|v|v.as_str()).collect::<std::collections::BTreeSet<_>>()!=record_ids||
                    record_ids.len()!=members.len(){
                    return Err("原版分布圆尺寸、中心或成员不一致".into());
                }
            }
            let mut expected=std::collections::BTreeSet::new();
            let mut seen=std::collections::BTreeSet::new();
            for (member,site) in members.iter().zip(sites){
                let name=member["feature"].as_str().ok_or("原版计数孔成员身份缺失")?;
                let faces=serde_json::from_value::<Vec<u64>>(member["binding"]["face_topology_ids"].clone()).map_err(|e|format!("原版计数孔组成面无效：{e}"))?;
                let point=serde_json::from_value::<[f64;3]>(site["site_mm"].clone()).map_err(|e|format!("原版计数孔口坐标无效：{e}"))?;
                if site["feature"].as_str()!=Some(name)||!covers.iter().any(|c|c.as_str()==Some(name))||!seen.insert(name)||
                    !site["site_face_topology_id"].as_u64().is_some_and(|f|faces.contains(&f))||
                    point.iter().any(|v|!v.is_finite())||
                    !member["visible_views"].as_array().is_some_and(|a|a.iter().any(|v|v.as_str()==Some(view.label())))||
                    faces.iter().any(|&f|!expected.insert(f)){
                    return Err("原版计数孔组成面、位置或成员不一致".into());
                }
            }
            if expected!=actual{return Err("计数孔汇总面引用不一致".into());}
        }else{
            let link=&inventory["requirement_links"][index];
            let expected=serde_json::from_value::<std::collections::BTreeSet<u64>>(link["native_stage_binding"]["face_topology_ids"].clone())
                .map_err(|e|format!("原版孔径阶段面引用缺失：{e}"))?;
            if row["placement_family"]=="hole"&&(row["record_id"].as_str().is_none_or(str::is_empty)||
                row["record_id"]!=link["native_stage_binding"]["record_id"]){return Err("原版孔径识别记录身份不一致".into());}
            if link["requirement_id"].as_str()!=Some(id)||row["role"]!=link["links"]["role"]||
                expected!=actual||!row["site_face_topology_id"].as_u64().is_some_and(|f|actual.contains(&f)){

                return Err("原版孔径阶段或孔口身份不一致".into());
            }
        }
        let polylines=serde_json::from_value::<Vec<Vec<[f64;2]>>>(row["polylines_mm"].clone()).map_err(|e|format!("原版 PMI 笔画无效：{e}"))?;
        if polylines.is_empty()||polylines.iter().any(|l|l.len()<2)||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){
            return Err("原版 PMI 笔画不完整".into());
        }
        dimensions.push(NativeDimension{view,id:id.into(),claim_ids:vec![id.into()],text:text.into(),face_ids,section_only,reference_only:false,polylines});
    }
    if inventory["native_pmi_placed_count"].as_u64()!=Some(dimensions.len() as u64){
        return Err("原版 PMI 已布局计数不一致".into());
    }
    let by_id=rows.iter().filter_map(|row|Some((row["requirement_id"].as_str()?,row))).collect::<std::collections::BTreeMap<_,_>>();
    let mut published=Vec::with_capacity(dimensions.len());
    for mut dimension in dimensions{
        let row=by_id[dimension.id.as_str()];
        if !row["combined_claim_ids"].is_null(){
            let claims=serde_json::from_value::<Vec<String>>(row["combined_claim_ids"].clone()).map_err(|e|format!("原版组合标注身份无效：{e}"))?;
            let [primary,secondary]=claims.as_slice()else{return Err("原版组合锥面须关联两个尺寸要求".into());};
            let a=by_id.get(primary.as_str()).ok_or("原版组合主尺寸缺失")?;
            let b=by_id.get(secondary.as_str()).ok_or("原版组合角度缺失")?;
            if primary==secondary||!claims.contains(&dimension.id)||a["status"]!="native_group_cone_placed"||b["status"]!="native_group_cone_placed"||
                !matches!((a["role"].as_str(),b["role"].as_str()),(Some("countersink.diameter"),Some("countersink.angle"))|(Some("mouth_chamfer.size"),Some("mouth_chamfer.angle"))|(Some("far_mouth_chamfer.size"),Some("far_mouth_chamfer.angle")))||
                ["combined_claim_ids","view","count","face_topology_ids","polylines_mm","text"].iter().any(|key|a[*key]!=b[*key]){
                return Err("原版组合锥面标注的两个要求或绘制结果不一致".into());
            }
            let first=a["members"].as_array().ok_or("原版组合锥面成员缺失")?;
            let second=b["members"].as_array().ok_or("原版组合锥角成员缺失")?;
            if first.len()!=second.len()||!first.iter().zip(second).all(|(a,b)|["feature","record_id","face_topology_ids","rim_edge_topology_id"].iter().all(|key|a[*key]==b[*key])){
                return Err("原版组合锥面尺寸未绑定同一个物理孔口".into());
            }
            if dimension.id!=*primary{continue;}
            dimension.claim_ids=claims;
        }
        published.push(dimension);
    }
    Ok(published)
}

/// Reference annotations are independent of established planner requirements.
pub(crate) fn native_reference_dimensions(inventory:&serde_json::Value)->Result<Vec<NativeDimension>,String>{
    let bindings=inventory["native_feature_reference_bindings"].as_array().ok_or("原版参考标注关联缺失")?;
    let rows=inventory["native_feature_reference_placement"].as_array().ok_or("原版参考标注布局缺失")?;
    let conveyed=inventory["conveyed"].as_array().ok_or("原版延后尺寸清单缺失")?;
    let projections=inventory["projection_index"].as_array().ok_or("原版参考投影索引缺失")?;
    if !inventory["section_context"].is_null()||rows.len()!=bindings.len(){return Err("原版参考标注作用域或数量不一致".into());}
    let mut dimensions=Vec::new();
    let mut seen=std::collections::BTreeSet::new();
    let mut deferred_seen=std::collections::BTreeSet::new();
    for (binding,row) in bindings.iter().zip(rows){
        let id=binding["reference_id"].as_str().ok_or("原版参考 ID 缺失")?;
        if row["reference_id"].as_str()!=Some(id)||!seen.insert(id){return Err("原版参考身份重复或不符".into());}
        let deferred=binding["deferred_id"].as_str().filter(|s|!s.is_empty()).ok_or("原版延后项 ID 缺失")?;
        if !deferred_seen.insert(deferred){return Err("原版延后项重复关联".into());}
        if row["status"]=="unplaced"{continue;}
        let record=binding["record_id"].as_str().filter(|s|!s.is_empty()).ok_or("原版参考特征身份缺失")?;
        if id.strip_prefix("ref:")!=Some(record){return Err("原版参考记录身份不一致".into());}
        if row["status"]!="native_reference_placed"||row["deferred_id"].as_str()!=Some(deferred)||
            row["record_id"]!=binding["record_id"]||row["text"]!=binding["text"]||
            conveyed.iter().filter(|c|c["id"].as_str()==Some(deferred)).count()!=1||
            !conveyed.iter().any(|c|c["id"].as_str()==Some(deferred)&&c["by"].as_array().is_some_and(Vec::is_empty)&&
                c["why"].as_str().is_some_and(|s|s.starts_with("deferred:"))){
            return Err("原版参考标注与延后记录不一致".into());
        }
        let text=row["text"].as_str().filter(|t|t.ends_with(" REF")).ok_or("原版参考标注缺少 REF")?;
        let view=ProjectionView::ORTHOGRAPHIC.into_iter().find(|v|row["view"].as_str()==Some(v.label())).ok_or("原版参考视图无效")?;
        let face_ids=serde_json::from_value::<Vec<u64>>(row["face_topology_ids"].clone()).map_err(|e|format!("原版参考面无效：{e}"))?;
        let expected=serde_json::from_value::<Vec<u64>>(binding["binding"]["face_topology_ids"].clone()).map_err(|e|format!("原版参考面无效：{e}"))?;
        let site=row["site_face_topology_id"].as_u64().ok_or("原版参考位置面缺失")?;
        let point=serde_json::from_value::<[f64;3]>(row["site_mm"].clone()).map_err(|e|format!("原版参考位置无效：{e}"))?;
        if face_ids.is_empty()||face_ids!=expected||face_ids.iter().collect::<std::collections::BTreeSet<_>>().len()!=face_ids.len()||
            !face_ids.contains(&site)||point.iter().any(|v|!v.is_finite())||
            !binding["sites"].as_array().is_some_and(|sites|sites.iter().any(|f|
                f["binding"]["face_topology_ids"].as_array().is_some_and(|ids|ids.len()==1&&ids[0].as_u64()==Some(site))&&
                f["binding"]["projection_candidates"].as_array().is_some_and(|ps|ps.iter().any(|p|p["view"].as_str()==Some(view.label())&&p["hidden"]==false&&projections.contains(p))))){
            return Err("原版参考标注面、位置或可见投影不一致".into());
        }
        let polylines=serde_json::from_value::<Vec<Vec<[f64;2]>>>(row["polylines_mm"].clone()).map_err(|e|format!("原版参考笔画无效：{e}"))?;
        if polylines.is_empty()||polylines.iter().any(|l|l.len()<2)||polylines.iter().flatten().flatten().any(|v|!v.is_finite()){
            return Err("原版参考笔画不完整".into());
        }
        dimensions.push(NativeDimension{view,id:id.into(),claim_ids:vec![id.into()],text:text.into(),face_ids,section_only:false,reference_only:true,polylines});
    }
    if inventory["native_feature_reference_placed_count"].as_u64()!=Some(dimensions.len() as u64){return Err("原版参考标注计数不一致".into());}
    Ok(dimensions)
}

pub(crate) fn export_svg(inputs:&[SheetInput<'_>], options:&SheetOptions, title:&str, section_label:Option<&str>)->Result<String,String>{
    export_svg_with_native(inputs,options,title,section_label,&[])
}

pub(crate) fn export_svg_with_native(inputs:&[SheetInput<'_>], options:&SheetOptions, title:&str, section_label:Option<&str>,native:&[NativeDimension])->Result<String,String>{
    export_svg_with_native_centerlines(inputs,options,title,section_label,native,&[])
}

pub(crate) fn export_svg_with_native_centerlines(inputs:&[SheetInput<'_>], options:&SheetOptions, title:&str, section_label:Option<&str>,native:&[NativeDimension],centerlines:&[NativeCenterline])->Result<String,String>{
    render_sheet(inputs,options,title,section_label,native,centerlines,None)
}

/// Paper-space vector snapshot for the interactive viewport. The same
/// validated layout and coordinate transform are used for SVG and preview.
pub(crate) fn preview_projection_sheet(inputs:&[SheetInput<'_>], options:&SheetOptions,title:&str)->Result<crate::drawing_workspace::Page,String>{
    preview_native_sheet(inputs,options,title,&[],&[])
}

pub(crate) fn preview_native_sheet(inputs:&[SheetInput<'_>], options:&SheetOptions,title:&str,native:&[NativeDimension],centerlines:&[NativeCenterline])->Result<crate::drawing_workspace::Page,String>{
    preview_sheet(inputs,options,title,None,native,centerlines)
}

pub(crate) fn preview_sheet(inputs:&[SheetInput<'_>],options:&SheetOptions,title:&str,section_label:Option<&str>,native:&[NativeDimension],centerlines:&[NativeCenterline])->Result<crate::drawing_workspace::Page,String>{
    let mut page=crate::drawing_workspace::Page::default();
    let svg=render_sheet(inputs,options,title,section_label,native,centerlines,Some(&mut page))?;
    page.svg=svg;
    Ok(page)
}

/// Publish the original planner result against the exact projection snapshot.
/// Both the workspace and SVG export consume the same validated strokes.
pub(crate) fn preview_planned_sheet(
    inputs: &[SheetInput<'_>], options: &SheetOptions, title: &str,
    section_label: Option<&str>, geometry_id: u64, mut inventory: serde_json::Value,
) -> Result<crate::drawing_workspace::Page, String> {
    let mut cached = Vec::new();
    for input in inputs {
        if input.backend != "Haecceity" {
            return Err("备用投影不能绑定原版尺寸".into());
        }
        for curve in &input.drawing.curves {
            cached.push(crate::drawing_requirements::projection_row(curve)?);
        }
    }
    crate::drawing_requirements::verify_projection_snapshot(&cached, &inventory)?;
    if inventory["section_context"].is_null() != section_label.is_none() {
        return Err("原版尺寸规划与图纸视图作用域不一致".into());
    }
    let mut dimensions = if options.annotations { native_dimensions(&inventory)? } else { Vec::new() };
    if options.feature_reference_notes && section_label.is_none() {
        dimensions.extend(native_reference_dimensions(&inventory)?);
    }
    let marks = if options.centerlines { native_centerlines(&inventory)? } else { Vec::new() };
    if options.centerlines {
        inventory["native_centerline_report"] = centerline_report(&marks);
    }
    // Count only annotations on views actually included in the sheet.
    let shown = |view| inputs.iter().any(|input| input.view == view)
        && (section_label.is_some() || options.isometric || view != ProjectionView::Isometric)
        && (section_label.is_some() || !options.omit_views.iter().any(|label| label == view.label()));
    let placed:usize = dimensions.iter().filter(|d| !d.reference_only && shown(d.view)).map(|d|d.claim_ids.len()).sum();
    let references = dimensions.iter().filter(|d| d.reference_only && shown(d.view)).count();
    let centers = marks.iter().filter(|m| shown(m.view)).count();
    let required = inventory["required"].as_array().map_or(0, Vec::len);
    let mut page = preview_sheet(inputs, options, title, section_label, &dimensions, &marks)?;
    let sizes = if options.annotations { format!("尺寸 {placed}/{required}") } else { "尺寸关闭".into() };
    page.annotation_summary = format!("{sizes} · REF {references} · 中心标记/轴线 {centers}");
    if placed + references + centers == 0 {
        page.annotation_summary.push_str(" · 无满足当前视图证据的已放置标注");
    }
    if options.annotations && placed < required {
        if let Some(reasons) = inventory["native_pmi_unplaced_reason_counts"].as_object() {
            let mut reasons: Vec<_> = reasons.iter().filter_map(|(reason, count)| {
                count.as_u64().map(|count| (reason, count))
            }).collect();
            reasons.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(b.0)));
            if let Some((reason, count)) = reasons.first() {
                page.annotation_summary.push_str(&format!(" · 主要未放置原因 {reason} ({count})"));
            }
        }
    }
    page.svg = attach_native_dimension_plan(page.svg, &inventory, geometry_id)?;
    Ok(page)
}

/// Preferred drawing scales (largest first) used when the sheet scale is Auto.
const PREFERRED_SCALES: [(f64, &str); 13] = [(10., "10:1"), (5., "5:1"), (2., "2:1"), (1., "1:1"), (0.5, "1:2"), (0.2, "1:5"), (0.1, "1:10"), (0.05, "1:20"), (0.02, "1:50"), (0.01, "1:100"), (0.005, "1:200"), (0.002, "1:500"), (0.001, "1:1000")];

/// Allocate paper-space cells for a grid of projected views. Each view asks
/// for the room its geometry plus annotation reserve needs at `scale`; column
/// widths and row heights follow those needs (so a tall, thin part gets a tall
/// cell instead of an equal quarter sheet), and leftover area is shared out
/// evenly so every view keeps a generous, balanced boundary around its content.
/// Each entry is `(col, row, span_x, span_y, pad_x, pad_y)` in model / paper
/// millimetres, where `pad_x` / `pad_y` are the *total* padding added around
/// that view's content (label row + annotation breathing room), not per side.
/// Returns `(col_x, col_w, row_y, row_h)` or `None` when the views cannot fit
/// at this scale.
fn allocate_view_grid(
    views: &[(usize, usize, f64, f64, f64, f64)],
    cols: usize, rows: usize, left: f64, top: f64, avail_w: f64, avail_h: f64, scale: f64,
) -> Option<(Vec<f64>, Vec<f64>, Vec<f64>, Vec<f64>)> {
    if cols == 0 || rows == 0 || views.is_empty() || !scale.is_finite() || scale <= 0.
        || ![left, top, avail_w, avail_h].iter().all(|v| v.is_finite()) || avail_w <= 0. || avail_h <= 0. {
        return None;
    }
    let mut need_col = vec![0.0_f64; cols];
    let mut need_row = vec![0.0_f64; rows];
    for &(col, row, span_x, span_y, pad_x, pad_y) in views {
        if col >= cols || row >= rows || ![span_x, span_y, pad_x, pad_y].iter().all(|v| v.is_finite() && *v >= 0.) { return None; }
        need_col[col] = need_col[col].max(span_x * scale + pad_x);
        need_row[row] = need_row[row].max(span_y * scale + pad_y);
    }
    let total_w: f64 = need_col.iter().sum();
    let total_h: f64 = need_row.iter().sum();
    if total_w > avail_w + 1e-9 || total_h > avail_h + 1e-9 || total_w <= 0. || total_h <= 0. { return None; }
    // Share the leftover sheet area equally between columns / rows: each view
    // keeps a generous, balanced boundary around its content, close to the
    // classic quadrant grid but never squeezing a view below its own need.
    let grow = |needs: &[f64], total: f64, avail: f64| -> Vec<f64> {
        let extra = (avail - total).max(0.0);
        let share = extra / needs.len() as f64;
        needs.iter().map(|n| n + share).collect()
    };
    let col_w = grow(&need_col, total_w, avail_w);
    let row_h = grow(&need_row, total_h, avail_h);
    let mut col_x = Vec::with_capacity(cols);
    let mut x = left;
    for w in &col_w { col_x.push(x); x += w; }
    let mut row_y = Vec::with_capacity(rows);
    let mut y = top;
    for h in &row_h { row_y.push(y); y += h; }
    Some((col_x, col_w, row_y, row_h))
}

/// One projection-only view placed on a sheet with an arbitrary layout. Used
/// for single-view sheets, basic views (six orthographic / isometric / current
/// 3D camera direction) and associated projection views.
pub(crate) struct ViewSheetInput<'a> {
    pub(crate) kind: ProjectionView,
    pub(crate) label: String,
    pub(crate) drawing: &'a DrawingView,
    pub(crate) backend: &'a str,
}

pub(crate) fn preview_views_sheet(
    inputs: &[ViewSheetInput<'_>], options: &SheetOptions, title: &str,
) -> Result<crate::drawing_workspace::Page, String> {
    if inputs.is_empty() { return Err("没有可放置的视图".into()); }
    if inputs.len() > 12 { return Err("单张图纸视图数量超限".into()); }
    let [width, height] = options.paper.dimensions(options.landscape);
    if [options.outline_mm, options.thin_mm, options.annotation_text_mm].iter().any(|n| !n.is_finite() || *n <= 0.)
        || options.thin_mm > options.outline_mm || options.outline_mm > 2. || options.annotation_text_mm > 10. {
        return Err("线宽或标注字高无效".into());
    }
    if ![options.binding_margin_mm, options.frame_margin_mm, options.frame_line_mm, options.annotation_stroke_mm, options.hidden_dash_mm, options.hidden_gap_mm]
        .iter().all(|v| v.is_finite() && *v > 0.)
        || options.binding_margin_mm > 40. || options.frame_margin_mm > 30. || options.frame_line_mm > 2.
        || options.hidden_dash_mm > 20. || options.hidden_gap_mm > 10. {
        return Err("图框留边或隐藏线参数无效".into());
    }
    let mut bounds = Vec::with_capacity(inputs.len());
    for input in inputs {
        if !options.allow_reference_backend && input.backend != "Haecceity" {
            return Err(format!("{} 来源为 {}，未启用备用 HLR 导出", input.label, input.backend));
        }
        if input.drawing.view != Some(input.kind) {
            return Err(format!("{} 视图身份不一致", input.label));
        }
        let mut b = Bounds::empty();
        for c in &input.drawing.curves {
            if !visible(c.line_class, options) { continue; }
            for &p in &c.points { b.include(mapped(input.kind, p))?; }
            if let Some(exact) = &c.exact { include_exact_bounds(&mut b, input.kind, exact)?; }
        }
        if !b.valid() { return Err(format!("{} 无可绘制曲线", input.label)); }
        bounds.push(b);
    }
    let count = inputs.len();
    let cols = if count <= 1 { 1 } else if count <= 4 { 2 } else { 3 };
    let rows = count.div_ceil(cols);
    let left = if options.frame { options.binding_margin_mm } else { 8. };
    let right = options.frame_margin_mm;
    let top = options.frame_margin_mm;
    let bottom = options.frame_margin_mm + if options.title_block { 30. } else { 0. };
    // Total padding around each view: 12 mm across; vertically a 7 mm label
    // row on top, the annotation text height and 4 mm breathing room below.
    let pad_x = 12.;
    let pad_y = 11. + options.annotation_text_mm;
    let needs: Vec<(usize, usize, f64, f64, f64, f64)> = bounds.iter().enumerate()
        .map(|(index, b)| (index % cols, index / cols, b.span(0), b.span(1), pad_x, pad_y)).collect();
    let layout_at = |scale: f64| allocate_view_grid(&needs, cols, rows, left, top, width - left - right, height - top - bottom, scale);
    let (scale, scale_label, layout) = if let Some(ratio) = options.scale.ratio() {
        let Some(layout) = layout_at(ratio) else { return Err(format!("比例 {} 无法放入当前图纸，请更改比例或图幅", options.scale.label())); };
        (ratio, options.scale.label().to_string(), layout)
    } else {
        let mut chosen = None;
        for &(ratio, label) in &PREFERRED_SCALES {
            if let Some(layout) = layout_at(ratio) { chosen = Some((ratio, label.to_string(), layout)); break; }
        }
        chosen.ok_or("自动比例超出支持范围 1:1000")?
    };
    let (col_x, col_w, row_y, row_h) = layout;
    let mut page = crate::drawing_workspace::Page::default();
    page.size_mm = [width, height];
    page.scale_label = scale_label.clone();
    page.backend = inputs.first().map(|input| input.backend.to_owned()).unwrap_or_default();
    page.views = inputs.iter().map(|input| input.label.clone()).collect();
    if options.frame {
        page.rectangle([left, top], [width - right, height - options.frame_margin_mm], options.frame_line_mm);
    }
    let mut svg = format!(r#"<svg xmlns="http://www.w3.org/2000/svg" width="{width}mm" height="{height}mm" viewBox="0 0 {width} {height}" data-scale="{scale_label}"><rect width="100%" height="100%" fill="white"/>"#);
    if options.frame {
        let _ = write!(svg, r#"<rect x="{left}" y="{top}" width="{}" height="{}" fill="none" stroke="black" stroke-width="{}"/>"#, width - left - right, height - top - options.frame_margin_mm, options.frame_line_mm);
    }
    if options.title_block {
        let x = (width - right - 180.).max(left);
        let y = height - options.frame_margin_mm - 28.;
        let w = width - right - x;
        page.rectangle([x, y], [width - right, y + 28.], 0.35);
        for row in 1..4 {
            let at = y + row as f64 * 7.;
            page.line(vec![[x, at], [width - right, at]], 0.35, None, None);
        }
        let _ = write!(svg, r#"<g data-title-block="drafton" fill="none" stroke="black" stroke-width="0.35"><rect x="{x}" y="{y}" width="{w}" height="28"/>"#);
        for row in 1..4 {
            let at = y + row as f64 * 7.;
            let _ = write!(svg, r#"<path d="M {x} {at} H {}"/>"#, width - right);
        }
        svg.push_str("</g>");
        let projection = if options.first_angle { "第一角法" } else { "第三角法" };
        let rows = [
            format!("{}  |  图号：{}", title, options.drawing_number),
            format!("{}  比例 {}  单位 mm  {}", projection, scale_label, options.paper.label()),
            format!("材料：{}  |  版本：{}", options.material, options.revision),
            format!("制图：{}  |  审核：{}", options.author, options.checker),
        ];
        for (row, line) in rows.iter().enumerate() {
            page.labels.push(crate::drawing_workspace::PageLabel { position: [x + 2., y + 3.5 + row as f64 * 7.], text: line.clone(), centred: false, view: None, rotation_deg: 0.0 });
            let estimated = line.chars().map(|c| if c.is_ascii() { 2.1 } else { 3.5 }).sum::<f64>();
            let fit_attr = if estimated > w - 4. { format!(r#" textLength="{}" lengthAdjust="spacingAndGlyphs""#, w - 4.) } else { String::new() };
            let _ = write!(svg, r#"<text x="{}" y="{}" font-size="3.5" font-family="sans-serif"{fit_attr}>{}</text>"#, x + 2., y + 5.5 + row as f64 * 7., xml(line));
        }
    }
    for (index, (input, b)) in inputs.iter().zip(&bounds).enumerate() {
        let col = index % cols;
        let row = index / cols;
        let cx = col_x[col] + col_w[col] * 0.5;
        let cy = row_y[row] + row_h[row] * 0.5;
        let map = |p: [f64; 2]| {
            let p = mapped(input.kind, p);
            [cx + (p[0] - b.midpoint(0)) * scale, cy - (p[1] - b.midpoint(1)) * scale]
        };
        let half_w = b.span(0) * scale * 0.5;
        let half_h = b.span(1) * scale * 0.5;
        page.view_anchors.push([cx, cy]);
        page.view_bounds.push([[cx - half_w, cy - half_h], [cx + half_w, cy + half_h]]);
        page.begin_view(index);
        page.labels.push(crate::drawing_workspace::PageLabel { position: [cx, row_y[row] + 3.], text: input.label.clone(), centred: true, view: Some(index), rotation_deg: 0.0 });
        let _ = write!(svg, r#"<g data-view="{}" data-hlr-backend="{}" data-view-index="{}" data-anchor-x="{cx:.6}" data-anchor-y="{cy:.6}"><text x="{}" y="{}" font-size="3.5" text-anchor="middle">{}</text>"#, xml(&input.label), xml(input.backend), index, cx, row_y[row] + 5., xml(&input.label));
        for c in input.drawing.curves.iter().filter(|c| visible(c.line_class, options)) {
            if c.points.len() < 2 { continue; }
            let (path, representation, metadata) = svg_curve_path(&c.points, c.exact.as_ref(), scale, &map)?;
            let exact_attr = metadata.map(|value| format!(" data-exact-mm=\"{}\"", xml(&value.to_string()))).unwrap_or_default();
            let stroke = if matches!(c.line_class, DrawingLineClass::VisibleOutline | DrawingLineClass::VisibleSharp) { options.outline_mm } else { options.thin_mm };
            let dash = if c.line_class.is_hidden() { format!(r#" stroke-dasharray="{} {}""#, options.hidden_dash_mm, options.hidden_gap_mm) } else { String::new() };
            page.line(c.points.iter().copied().map(&map).collect(), stroke, c.line_class.is_hidden().then_some([options.hidden_dash_mm, options.hidden_gap_mm]), Some(c.source));
            let _ = write!(svg, r#"<path d="{path}" data-rendering="{representation}"{exact_attr} fill="none" stroke="black" stroke-width="{stroke}"{dash}/>"#);
        }
        svg.push_str("</g>");
        page.end_view();
    }
    let bounds_snapshot = page.view_bounds.clone();
    let mut extras_preview = Some(&mut page);
    draw_annotation_extras(&mut svg, &mut extras_preview, options, title, &bounds_snapshot);
    drop(extras_preview);
    svg.push_str("</svg>");
    page.svg = svg;
    Ok(page)
}

/// Result of separating a native PMI stroke group into drawing geometry
/// (witness / dimension / leader lines and arrowheads) and its text glyphs.
/// All coordinates are paper millimetres.
struct NativeDimensionSplit { geometry: Vec<Vec<[f64;2]>>, text_anchor: Option<([f64;2], bool)> }

/// The kernel lays out PMI text glyphs as strokes that are shrunk to fit the
/// dimension gap (often 10–100× smaller than the sheet text height), so those
/// glyph strokes read as a smudge when zoomed. Split them off: strokes that are
/// long, or short strokes touching a long stroke (arrowheads and the dimension
/// line stubs flanking the text), are geometry; the remaining short strokes
/// cluster where real vector text must be drawn.
fn split_native_dimension(polylines: &[Vec<[f64;2]>]) -> NativeDimensionSplit {
    let bbox = |line: &[[f64;2]]| -> ([f64;2],[f64;2]) {
        let mut min=[f64::INFINITY;2]; let mut max=[f64::NEG_INFINITY;2];
        for p in line { for k in 0..2 { min[k]=min[k].min(p[k]); max[k]=max[k].max(p[k]); } }
        (min,max)
    };
    let length = |line: &[[f64;2]]| -> f64 { line.windows(2).map(|w| (w[1][0]-w[0][0]).hypot(w[1][1]-w[0][1])).sum() };
    let boxes: Vec<_> = polylines.iter().map(|l| bbox(l)).collect();
    let lengths: Vec<f64> = polylines.iter().map(|l| length(l)).collect();
    let extent = |bb: ([f64;2],[f64;2])| (bb.1[0]-bb.0[0]).max(bb.1[1]-bb.0[1]);
    // Witness / dimension / leader lines: long on paper (or long stroke).
    let long: Vec<usize> = (0..polylines.len()).filter(|&i| extent(boxes[i]) >= 1.5 || lengths[i] >= 3.0).collect();
    // Exact distance between a stroke bbox and a polyline (segment vs AABB).
    let point_bbox_gap = |p: [f64;2], bb: ([f64;2],[f64;2])| -> f64 {
        let (min,max) = bb;
        let dx = (min[0]-p[0]).max(0.).max(p[0]-max[0]);
        let dy = (min[1]-p[1]).max(0.).max(p[1]-max[1]);
        dx.hypot(dy)
    };
    let point_segment_gap = |p: [f64;2], a: [f64;2], b: [f64;2]| -> f64 {
        let ab = [b[0]-a[0], b[1]-a[1]];
        let denom = ab[0]*ab[0] + ab[1]*ab[1];
        let t = if denom > 1e-18 { (((p[0]-a[0])*ab[0] + (p[1]-a[1])*ab[1]) / denom).clamp(0., 1.) } else { 0. };
        let q = [a[0] + ab[0]*t, a[1] + ab[1]*t];
        (p[0]-q[0]).hypot(p[1]-q[1])
    };
    let bbox_segment_gap = |bb: ([f64;2],[f64;2]), a: [f64;2], b: [f64;2]| -> f64 {
        let (min,max) = bb;
        let inside = |p: [f64;2]| p[0] >= min[0] && p[0] <= max[0] && p[1] >= min[1] && p[1] <= max[1];
        if inside(a) || inside(b) { return 0.; }
        let cross = |u: [f64;2], v: [f64;2]| u[0]*v[1] - u[1]*v[0];
        let intersect = |p: [f64;2], q: [f64;2], r: [f64;2], s: [f64;2]| -> bool {
            let pq = [q[0]-p[0], q[1]-p[1]];
            let rs = [s[0]-r[0], s[1]-r[1]];
            let d1 = cross(pq, [r[0]-p[0], r[1]-p[1]]);
            let d2 = cross(pq, [s[0]-p[0], s[1]-p[1]]);
            let d3 = cross(rs, [p[0]-r[0], p[1]-r[1]]);
            let d4 = cross(rs, [q[0]-r[0], q[1]-r[1]]);
            ((d1 > 0.) != (d2 > 0.)) && ((d3 > 0.) != (d4 > 0.))
        };
        let corners = [[min[0],min[1]], [max[0],min[1]], [max[0],max[1]], [min[0],max[1]]];
        for i in 0..4 {
            if intersect(a, b, corners[i], corners[(i+1)%4]) { return 0.; }
        }
        let mut best = point_bbox_gap(a, bb).min(point_bbox_gap(b, bb));
        for corner in corners { best = best.min(point_segment_gap(corner, a, b)); }
        best
    };
    let bbox_gap = |bb: ([f64;2],[f64;2]), line: &[[f64;2]]| -> f64 {
        line.windows(2).map(|w| bbox_segment_gap(bb, w[0], w[1])).fold(f64::INFINITY, f64::min)
    };
    // Small strokes are glyph candidates unless they are arrowheads or the
    // dimension-line stubs flanking the text (those touch a long stroke).
    let small: Vec<usize> = (0..polylines.len()).filter(|&i| extent(boxes[i]) <= 1.0).collect();
    let mut glyph: Vec<usize> = small.iter().copied()
        .filter(|&i| !long.iter().any(|&j| bbox_gap(boxes[i], &polylines[j]) <= 0.15))
        .collect();
    if glyph.is_empty() {
        // Tight dimensions (text squeezed between witness lines): every small
        // stroke belongs to the shrunken text/arrow cluster.
        glyph = small;
    }
    if glyph.is_empty() { return NativeDimensionSplit { geometry: polylines.to_vec(), text_anchor: None }; }
    // Cluster glyph strokes by bbox proximity; the text is the largest cluster.
    let mut clusters: Vec<Vec<usize>> = Vec::new();
    for &i in &glyph {
        let (min,max) = boxes[i];
        let mut joined = None;
        for (ci, cluster) in clusters.iter().enumerate() {
            let touches = cluster.iter().any(|&j| {
                let (cmin,cmax) = boxes[j];
                let dx = (min[0]-cmax[0]).max(0.).max(cmin[0]-max[0]);
                let dy = (min[1]-cmax[1]).max(0.).max(cmin[1]-max[1]);
                dx.max(dy) <= 0.5
            });
            if touches { joined = Some(ci); break; }
        }
        match joined { Some(ci) => clusters[ci].push(i), None => clusters.push(vec![i]) }
    }
    let Some(best) = clusters.iter().max_by_key(|cluster| (cluster.len(), cluster.iter().map(|&i| (boxes[i].1[0]-boxes[i].0[0])+(boxes[i].1[1]-boxes[i].0[1])).sum::<f64>() as u64)) else {
        return NativeDimensionSplit { geometry: polylines.to_vec(), text_anchor: None };
    };
    let mut min = [f64::INFINITY;2]; let mut max = [f64::NEG_INFINITY;2];
    for &i in best { for k in 0..2 { min[k]=min[k].min(boxes[i].0[k]); max[k]=max[k].max(boxes[i].1[k]); } }
    let center = [(min[0]+max[0])*0.5, (min[1]+max[1])*0.5];
    let vertical = (max[1]-min[1]) > (max[0]-min[0]) * 1.15;
    let geometry: Vec<Vec<[f64;2]>> = polylines.iter().enumerate().filter(|(i,_)| !best.contains(i)).map(|(_,l)| l.clone()).collect();
    NativeDimensionSplit { geometry, text_anchor: Some((center, vertical)) }
}

fn sheet_margins(options: &SheetOptions) -> (f64, f64, f64, f64) {
    let left = if options.frame { options.binding_margin_mm } else { 8. };
    let right = options.frame_margin_mm;
    let top = options.frame_margin_mm;
    let bottom = options.frame_margin_mm + if options.title_block { 30. } else { 0. };
    (left, right, top, bottom)
}

/// Emit a paper-space line into both the interactive page snapshot and the SVG.
fn emit_extra_line(page: &mut Option<&mut crate::drawing_workspace::Page>, svg: &mut String, points: &[[f64;2]], width: f64, dash: Option<[f64;2]>) {
    if points.len() < 2 || points.iter().flatten().any(|v| !v.is_finite()) || !width.is_finite() || width <= 0. { return; }
    if let Some(p) = page.as_deref_mut() { p.line(points.to_vec(), width, dash, None); }
    let mut path = String::new();
    for (i, point) in points.iter().enumerate() {
        let _ = write!(path, "{} {:.4} {:.4} ", if i == 0 { "M" } else { "L" }, point[0], point[1]);
    }
    let dash_attr = dash.map(|[a, b]| format!(r#" stroke-dasharray="{a} {b}""#)).unwrap_or_default();
    let _ = write!(svg, r#"<path d="{}" fill="none" stroke="black" stroke-width="{width:.4}"{dash_attr}/>"#, path.trim_end());
}

/// Emit paper-space text into both the interactive page snapshot and the SVG.
fn emit_extra_text(page: &mut Option<&mut crate::drawing_workspace::Page>, svg: &mut String, pos: [f64;2], text: &str, height: f64, anchor: &str, rotation_deg: f32) {
    if text.is_empty() || !height.is_finite() || height <= 0. || pos.iter().any(|v| !v.is_finite()) { return; }
    let centred = anchor == "middle";
    if let Some(p) = page.as_deref_mut() {
        p.labels.push(crate::drawing_workspace::PageLabel { position: pos, text: text.to_owned(), centred, view: None, rotation_deg });
    }
    let anchor_attr = match anchor { "middle" => r#" text-anchor="middle""#, "end" => r#" text-anchor="end""#, _ => "" };
    let transform = if rotation_deg.abs() > 0.01 { format!(r#" transform="rotate({rotation_deg} {:.4} {:.4})""#, pos[0], pos[1]) } else { String::new() };
    let _ = write!(svg, r#"<text x="{:.4}" y="{:.4}"{anchor_attr} dominant-baseline="central" font-family="sans-serif" font-size="{height:.3}"{transform}>{}</text>"#, pos[0], pos[1], xml(text));
}

/// Parse BOM rows: each line is `名称,数量,材料,备注` (an optional numeric first
/// column is kept as the balloon/序号 number). Empty input yields one row built
/// from the sheet title and material.
fn parse_bom_rows(style: &AnnotationStyle, title: &str, material: &str) -> Vec<[String;5]> {
    let mut rows: Vec<[String;5]> = Vec::new();
    for line in style.bom_rows.lines().map(str::trim).filter(|line| !line.is_empty()) {
        let cells: Vec<&str> = line.split([',', '，', ';', '；', '\t']).map(str::trim).collect();
        let mut row: [String;5] = Default::default();
        let numbered = cells.len() >= 5 && !cells[0].is_empty() && cells[0].chars().all(|c| c.is_ascii_digit());
        if numbered { row[0] = cells[0].to_string(); }
        let body = if numbered { &cells[1..] } else { &cells[..] };
        if body.len() == 1 {
            row[1] = body[0].to_string();
        } else {
            for (i, cell) in body.iter().take(4).enumerate() { row[1 + i] = (*cell).to_string(); }
        }
        if row[0].is_empty() { row[0] = (rows.len() + 1).to_string(); }
        if row[2].is_empty() { row[2] = "1".into(); }
        rows.push(row);
    }
    if rows.is_empty() {
        rows.push(["1".into(), if title.trim().is_empty() { "构件".into() } else { title.trim().to_string() }, "1".into(), material.trim().to_string(), String::new()]);
    }
    rows
}

/// Draw the annotation-style extras selected in 出图样式 → 标注样式:
/// BOM table, numbered balloons, general tolerance / fit notes and the general
/// surface-roughness symbol. All coordinates are paper millimetres (SVG space).
fn draw_annotation_extras(svg: &mut String, page: &mut Option<&mut crate::drawing_workspace::Page>, options: &SheetOptions, title: &str, view_bounds: &[[[f64;2];2]]) {
    if !options.style.has_sheet_extras() { return; }
    let style = options.style.sanitized();
    let [width, height] = options.paper.dimensions(options.landscape);
    let (left, right, top, bottom) = sheet_margins(options);
    let thin = options.thin_mm.max(0.13);
    let rows = parse_bom_rows(&style, title, &options.material);
    if style.bom_enabled {
        let text_h = style.bom_text_mm;
        let row_h = style.bom_row_height_mm.max(text_h + 2.0);
        let columns = ["序号", "名称", "数量", "材料", "备注"];
        let base_widths = [14.0_f64, 56.0, 14.0, 30.0, 36.0];
        let total: f64 = base_widths.iter().sum();
        let available = (width - left - right - 12.0).max(40.0);
        let shrink = if total > available { available / total } else { 1.0 };
        let widths: Vec<f64> = base_widths.iter().map(|w| w * shrink).collect();
        let table_w: f64 = widths.iter().sum();
        let table_h = row_h * (rows.len() as f64 + 1.0);
        let margin = 6.0;
        let (x0, y0) = match style.bom_corner {
            BomCorner::TopLeft => (left + margin, top + margin),
            BomCorner::TopRight => (width - right - margin - table_w, top + margin),
            BomCorner::BottomLeft => (left + margin, height - bottom - margin - table_h),
            BomCorner::BottomRight => (width - right - margin - table_w, height - bottom - margin - table_h),
        };
        let _ = write!(svg, r#"<g data-annotation-style="bom" data-bom-corner="{}">"#, xml(style.bom_corner.label()));
        for r in 0..=(rows.len() + 1) {
            let y = y0 + r as f64 * row_h;
            emit_extra_line(page, svg, &[[x0, y], [x0 + table_w, y]], thin, None);
        }
        let mut x = x0;
        for w in &widths {
            emit_extra_line(page, svg, &[[x, y0], [x, y0 + table_h]], thin, None);
            x += w;
        }
        emit_extra_line(page, svg, &[[x0 + table_w, y0], [x0 + table_w, y0 + table_h]], thin, None);
        let mut cells: Vec<Vec<String>> = Vec::with_capacity(rows.len() + 1);
        cells.push(columns.iter().map(|c| c.to_string()).collect());
        cells.extend(rows.iter().map(|row| row.to_vec()));
        for (r, row) in cells.iter().enumerate() {
            let y = y0 + r as f64 * row_h + row_h * 0.5;
            let mut x = x0;
            for (i, w) in widths.iter().enumerate() {
                if let Some(text) = row.get(i).filter(|t| !t.is_empty()) {
                    emit_extra_text(page, svg, [x + 2.0, y], text, text_h, "start", 0.0);
                }
                x += w;
            }
        }
        svg.push_str("</g>");
    }
    if style.balloon_enabled {
        let radius = style.balloon_diameter_mm * 0.5;
        let leader = style.balloon_leader_mm;
        let spacing = style.balloon_diameter_mm + 3.0;
        let _ = write!(svg, r#"<g data-annotation-style="balloon">"#);
        for (index, row) in rows.iter().enumerate() {
            let (anchor, cx, cy) = match view_bounds.first().copied() {
                Some(b) => {
                    let anchor = [b[1][0] - (b[1][0] - b[0][0]) * 0.12, b[1][1] - (b[1][1] - b[0][1]) * 0.12];
                    let mut bx = b[1][0] + leader + radius;
                    let mut by = b[1][1] - radius - index as f64 * spacing;
                    if bx + radius > width - right - 2.0 { bx = b[0][0] - leader - radius; }
                    if bx - radius < left + 2.0 { bx = left + 2.0 + radius; }
                    if by - radius < top + 2.0 { by = top + 2.0 + radius; }
                    (anchor, bx, by)
                }
                None => ([left + 20.0, top + 20.0], width - right - radius - 6.0, top + 12.0 + radius + index as f64 * spacing),
            };
            let dir = [anchor[0] - cx, anchor[1] - cy];
            let len = dir[0].hypot(dir[1]).max(1e-6);
            let edge = [cx + dir[0] / len * radius, cy + dir[1] / len * radius];
            emit_extra_line(page, svg, &[edge, anchor], thin, None);
            let mut ring = Vec::with_capacity(33);
            for k in 0..=32 { let t = k as f64 * std::f64::consts::TAU / 32.0; ring.push([cx + radius * t.cos(), cy + radius * t.sin()]); }
            emit_extra_line(page, svg, &ring, thin, None);
            emit_extra_text(page, svg, [cx, cy], &row[0], style.balloon_text_mm.min(style.balloon_diameter_mm * 0.62), "middle", 0.0);
        }
        svg.push_str("</g>");
    }
    if style.roughness_enabled {
        let h = options.annotation_text_mm;
        let label = format!("Ra {}", format_number(style.roughness_ra));
        let text_w = label.chars().count() as f64 * h * 0.62;
        let x_text = width - right - 4.0 - text_w;
        let y_base = top + 6.0 + h;
        let sx = x_text - h * 1.9;
        let _ = write!(svg, r#"<g data-annotation-style="roughness">"#);
        // ISO 1302 basic symbol: a 60° tick; material-removal required closes the top.
        emit_extra_line(page, svg, &[[sx, y_base + h * 0.15], [sx + h * 0.38, y_base + h * 0.80], [sx + h * 1.35, y_base - h * 0.70]], thin, None);
        if style.roughness_remove_material {
            emit_extra_line(page, svg, &[[sx + h * 0.16, y_base - h * 0.02], [sx + h * 1.08, y_base - h * 0.02]], thin, None);
        } else {
            let c = [sx + h * 0.5, y_base + h * 0.05];
            let mut ring = Vec::with_capacity(17);
            for k in 0..=16 { let t = k as f64 * std::f64::consts::TAU / 16.0; ring.push([c[0] + h * 0.22 * t.cos(), c[1] + h * 0.22 * t.sin()]); }
            emit_extra_line(page, svg, &ring, thin, None);
        }
        emit_extra_text(page, svg, [x_text, y_base - h * 0.4], &label, h * 0.85, "start", 0.0);
        emit_extra_text(page, svg, [sx - h * 0.4, y_base - h * 0.4], "其余", h * 0.8, "end", 0.0);
        svg.push_str("</g>");
    }
    let mut notes: Vec<String> = Vec::new();
    let tolerance = style.general_tolerance.trim();
    if !tolerance.is_empty() {
        notes.push(if tolerance.starts_with("一般公差") || tolerance.contains('：') { tolerance.to_string() } else { format!("一般公差：{tolerance}") });
    }
    let fit = style.fit_note.trim();
    if !fit.is_empty() {
        notes.push(if fit.starts_with("配合") || fit.contains('：') { fit.to_string() } else { format!("配合：{fit}") });
    }
    if !notes.is_empty() {
        let x = (width - right - 180.0).max(left) + 2.0;
        let h = options.annotation_text_mm;
        let mut y = height - bottom - 3.0;
        let _ = write!(svg, r#"<g data-annotation-style="notes">"#);
        for note in notes.iter().rev() {
            emit_extra_text(page, svg, [x, y], note, h, "start", 0.0);
            y -= h + 2.0;
        }
        svg.push_str("</g>");
    }
}

/// Extra linear dimensions (`dimension_scheme` = baseline / chain) and the
/// hole table (`hole_table` = always / auto). Values come from the verified
/// native centreline coordinates (hole centres and diameters) and the view
/// geometry bounds, so every number is a real model measurement.
fn draw_scheme_extras(
    svg: &mut String,
    page: &mut Option<&mut crate::drawing_workspace::Page>,
    options: &SheetOptions,
    view_bounds: &[[[f64;2];2]],
    placements: &[(Bounds, f64, f64, f64)],
    kinds: &[ProjectionView],
    centerlines: &[NativeCenterline],
) {
    let style = options.style.sanitized();
    let scheme = options.dimension_scheme.as_str();
    let hole_table = options.hole_table.as_str();
    if !matches!(scheme, "baseline" | "chain") && hole_table == "off" { return; }
    let [_, height] = options.paper.dimensions(options.landscape);
    let (left, _right, _top, bottom) = sheet_margins(options);
    let thin = options.thin_mm.max(0.13);
    let h = options.annotation_text_mm.max(2.0);
    let fmt = |value: f64| -> String {
        let decimals = style.dimension_decimals.min(4) as usize;
        let mut s = format!("{value:.decimals$}");
        if style.dimension_trim_zeros && s.contains('.') {
            while s.ends_with('0') { s.pop(); }
            if s.ends_with('.') { s.pop(); }
        }
        s
    };
    // Distinct circular holes per view from the native centreline evidence.
    let mut holes_by_view: Vec<Vec<(f64, f64, f64)>> = Vec::with_capacity(kinds.len());
    for kind in kinds {
        let mut holes: Vec<(f64, f64, f64)> = Vec::new();
        for mark in centerlines.iter().filter(|m| m.view == *kind && m.axis_segment.is_none() && !m.pitch_circle) {
            if !mark.centre.iter().all(|v| v.is_finite()) || !mark.radius.is_finite() || mark.radius <= 0. { continue; }
            if holes.iter().any(|&(x, y, _)| (x - mark.centre[0]).hypot(y - mark.centre[1]) <= 0.5) { continue; }
            holes.push((mark.centre[0], mark.centre[1], mark.radius));
        }
        holes.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
        holes_by_view.push(holes);
    }
    if matches!(scheme, "baseline" | "chain") {
        for (view_index, holes) in holes_by_view.iter().enumerate() {
            if holes.is_empty() || view_index >= placements.len() { continue; }
            let (b, cx, cy, scale) = placements[view_index];
            let _ = cy;
            let to_paper = |x: f64| cx + (x - b.midpoint(0)) * scale;
            let label = kinds.get(view_index).map(|kind| kind.label()).unwrap_or("视图");
            let _ = write!(svg, r#"<g data-dimension-scheme="{}" data-view="{}">"#, xml(scheme), xml(label));
            let base_y = view_bounds[view_index][0][1] - 5.0;
            let ext_top = view_bounds[view_index][0][1] - 1.0;
            // Lane stacking avoids overlapping values on narrow spans.
            let mut lane_right = [f64::NEG_INFINITY; 2];
            let mut emit = |from_x: f64, to_x: f64, value: f64| {
                let px0 = to_paper(from_x);
                let px1 = to_paper(to_x);
                if !(px0.is_finite() && px1.is_finite()) || (px1 - px0).abs() < 1.0 { return; }
                let (x0, x1) = if px0 < px1 { (px0, px1) } else { (px1, px0) };
                let text = fmt(value);
                let text_w = text.chars().count() as f64 * h * 0.62;
                let mid = (x0 + x1) * 0.5;
                let mut lane = 0usize;
                if mid - text_w * 0.5 < lane_right[0] + 1.5 { lane = 1; }
                if lane == 1 && mid - text_w * 0.5 < lane_right[1] + 1.5 { lane = 0; }
                lane_right[lane] = lane_right[lane].max(mid + text_w * 0.5);
                let y = base_y - lane as f64 * (h + 2.0);
                emit_extra_line(page, svg, &[[x0, ext_top], [x0, y - 1.5]], thin, None);
                emit_extra_line(page, svg, &[[x1, ext_top], [x1, y - 1.5]], thin, None);
                emit_extra_line(page, svg, &[[x0, y], [x1, y]], thin, None);
                for (tip, sign) in [(x0, 1.0_f64), (x1, -1.0_f64)] {
                    emit_extra_line(page, svg, &[[tip, y], [tip + sign * 2.0, y + 0.6]], thin, None);
                    emit_extra_line(page, svg, &[[tip, y], [tip + sign * 2.0, y - 0.6]], thin, None);
                }
                emit_extra_text(page, svg, [mid, y + h * 0.75], &text, h, "middle", 0.0);
            };
            let mut coords: Vec<f64> = holes.iter().map(|hole| hole.0).collect();
            coords.sort_by(f64::total_cmp);
            let mut unique: Vec<f64> = Vec::new();
            for x in coords {
                if unique.last().map_or(true, |last| (x - last).abs() * scale >= 1.5) { unique.push(x); }
            }
            if scheme == "baseline" {
                let base = b.min[0];
                let mut targets = unique.clone();
                if targets.last().map_or(true, |last| (b.max[0] - last).abs() * scale >= 1.5) { targets.push(b.max[0]); }
                for target in targets {
                    let span = target - base;
                    if span <= 1e-6 { continue; }
                    emit(base, target, span);
                }
            } else {
                let mut chain = Vec::with_capacity(unique.len() + 2);
                chain.push(b.min[0]);
                for x in &unique { if (x - chain[chain.len() - 1]).abs() * scale >= 1.5 { chain.push(*x); } }
                if (b.max[0] - chain[chain.len() - 1]).abs() * scale >= 1.5 { chain.push(b.max[0]); }
                for pair in chain.windows(2) {
                    let span = pair[1] - pair[0];
                    if span > 1e-6 { emit(pair[0], pair[1], span); }
                }
            }
            svg.push_str("</g>");
        }
    }
    let total_holes: usize = holes_by_view.iter().map(Vec::len).sum();
    let show_hole_table = hole_table == "always" || (hole_table == "auto" && total_holes > 12);
    if show_hole_table {
        if let Some((view_index, holes)) = holes_by_view.iter().enumerate().find(|(_, holes)| !holes.is_empty()) {
            let row_h = 6.5_f64;
            let text_h = 3.0_f64;
            let widths = [12.0_f64, 26.0, 26.0, 26.0];
            let table_w: f64 = widths.iter().sum();
            let table_h = row_h * (holes.len() as f64 + 1.0);
            let x0 = left + 6.0;
            let y0 = (height - bottom - 6.0 - table_h).max(_top + 6.0);
            let label = kinds.get(view_index).map(|kind| kind.label()).unwrap_or("视图");
            let _ = write!(svg, r#"<g data-annotation-style="hole-table" data-view="{}">"#, xml(label));
            for r in 0..=(holes.len() + 1) {
                let y = y0 + r as f64 * row_h;
                emit_extra_line(page, svg, &[[x0, y], [x0 + table_w, y]], thin, None);
            }
            let mut x = x0;
            for w in &widths {
                emit_extra_line(page, svg, &[[x, y0], [x, y0 + table_h]], thin, None);
                x += w;
            }
            emit_extra_line(page, svg, &[[x0 + table_w, y0], [x0 + table_w, y0 + table_h]], thin, None);
            let mut rows: Vec<Vec<String>> = Vec::with_capacity(holes.len() + 1);
            let origin = placements.get(view_index).map(|(bounds, _, _, _)| bounds.min).unwrap_or([0.0, 0.0]);
            rows.push(vec!["序号".into(), "X(左)".into(), "Y(下)".into(), "直径".into()]);
            for (index, &(hx, hy, radius)) in holes.iter().enumerate() {
                rows.push(vec![format!("{}", index + 1), fmt(hx - origin[0]), fmt(hy - origin[1]), fmt(radius * 2.0)]);
            }
            for (r, row) in rows.iter().enumerate() {
                let y = y0 + r as f64 * row_h + row_h * 0.5;
                let mut x = x0;
                for (i, w) in widths.iter().enumerate() {
                    if let Some(text) = row.get(i).filter(|t| !t.is_empty()) {
                        emit_extra_text(page, svg, [x + w * 0.5, y], text, text_h, "middle", 0.0);
                    }
                    x += w;
                }
            }
            svg.push_str("</g>");
        }
    }
}

/// Compact decimal text for notes (e.g. 3.2 instead of 3.2000000000000002).
fn format_number(value: f64) -> String {
    if !value.is_finite() { return "0".into(); }
    let mut s = format!("{value:.3}");
    if s.contains('.') { while s.ends_with('0') { s.pop(); } if s.ends_with('.') { s.pop(); } }
    s
}

fn render_sheet(inputs:&[SheetInput<'_>], options:&SheetOptions, title:&str, section_label:Option<&str>,native:&[NativeDimension],centerlines:&[NativeCenterline],mut preview:Option<&mut crate::drawing_workspace::Page>)->Result<String,String>{
    if !centerlines.is_empty()&&(!options.centerlines||centerlines.iter().any(|m|m.section_only!=section_label.is_some())){return Err("中心线视图作用域不一致".into());}
    if native.iter().any(|d|d.section_only!=section_label.is_some()){
        return Err("原版 PMI 的普通/剖视图作用域不一致".into());
    }
    let [width,height]=options.paper.dimensions(options.landscape);
    if [options.outline_mm,options.thin_mm,options.annotation_text_mm].iter().any(|n|!n.is_finite()||*n<=0.) ||
        options.thin_mm>options.outline_mm || options.outline_mm>2. || options.annotation_text_mm>10. {
        return Err("线宽或标注字高无效".into());
    }
    if ![options.binding_margin_mm,options.frame_margin_mm,options.frame_line_mm,options.annotation_stroke_mm,options.hidden_dash_mm,options.hidden_gap_mm].iter().all(|v|v.is_finite()&&*v>0.)||
        options.binding_margin_mm>40.||options.frame_margin_mm>30.||options.frame_line_mm>2.||options.annotation_stroke_mm>options.outline_mm||options.hidden_dash_mm>20.||options.hidden_gap_mm>10.{return Err("图框留边、标注线宽或隐藏线参数无效".into());}
    if !options.hatch_spacing_mm.is_finite()||!(0.5..=20.).contains(&options.hatch_spacing_mm)||!options.hatch_angle_deg.is_finite(){return Err("剖面线间距或角度无效".into());}
    let mut ordered=Vec::new();
    if section_label.is_some(){
        if inputs.len()!=1{return Err("剖视图必须只包含一个原版剖切视图".into());}
        ordered.push((&inputs[0],0usize,0usize));
    }else{
        let layout=if options.first_angle {
            [(ProjectionView::Front,1,0),(ProjectionView::Top,1,1),(ProjectionView::Right,0,0),(ProjectionView::Isometric,0,1)]
        }else{
            [(ProjectionView::Front,0,1),(ProjectionView::Top,0,0),(ProjectionView::Right,1,1),(ProjectionView::Isometric,1,0)]
        };
        for (kind,col,row) in layout{
            if kind==ProjectionView::Isometric&&!options.isometric{continue;}
            if options.omit_views.iter().any(|label| label==kind.label()){continue;}
            let mut matches=inputs.iter().filter(|v|v.view==kind);
            let v=matches.next().ok_or_else(||format!("缺少 {}",kind.label()))?;
            if matches.next().is_some(){return Err(format!("重复 {}",kind.label()));}
            ordered.push((v,col,row));
        }
    }
    if section_label.is_none() {
        // When views are omitted, compact the grid so the remaining views do
        // not stay pinned to the right / bottom half of the sheet.
        let min_col = ordered.iter().map(|(_, col, _)| *col).min().unwrap_or(0);
        let min_row = ordered.iter().map(|(_, _, row)| *row).min().unwrap_or(0);
        for (_, col, row) in &mut ordered { *col -= min_col; *row -= min_row; }
    }
    let mut bounds=Vec::new();
    let mut view_margins: Vec<(f64, f64)> = Vec::new();
    if let Some(page)=preview.as_deref_mut(){
        page.backend=inputs.first().map(|input|input.backend.to_owned()).unwrap_or_default();
        page.views=ordered.iter().map(|(input,_,_)|section_label.unwrap_or(input.view.label()).to_owned()).collect();
        page.view_anchors.clear();
        page.view_bounds.clear();
    }
    for (input,_,_) in &ordered {
        let mut label_reserve=0.0_f64;
        if !options.allow_reference_backend && input.backend!="Haecceity" {return Err(format!("{} 来源为 {}，未启用备用 HLR 导出",input.view.label(),input.backend));}
        if input.drawing.view!=Some(input.view){return Err("视图身份不一致".into());}
        let mut b=Bounds::empty();
        for c in &input.drawing.curves{
            if !visible(c.line_class,options){continue;}
            for &p in &c.points {b.include(mapped(input.view,p))?;}
            if let Some(exact)=&c.exact{include_exact_bounds(&mut b,input.view,exact)?;}
        }
        if let Some(section)=input.section{
            if section_label.is_none(){return Err("普通工程视图不能包含剖切轮廓".into());}
            for &point in section.paths.iter().flatten(){b.include(mapped(input.view,point))?;}
        }
        if !b.valid(){return Err(format!("{} 无可绘制曲线",input.view.label()));}
        for a in input.annotations.iter().filter(|a|show_annotation(a,options)){
            if a.view!=input.view{return Err("标注与投影视图身份不一致".into());}
            // Reject stale annotations before fitting or rendering the sheet.
            // Typed identities distinguish an edge and face with the same ID.
            let known=|source:ProjectionSource|input.drawing.curves.iter()
                .any(|c|c.source==source||c.source_entities.contains(&source));
            if !known(a.source)&&!a.related_sources.iter().copied().any(known){
                return Err(format!("{} 标注没有当前投影来源",input.view.label()));
            }
            if a.geometry.len()%2!=0{return Err("标注线段端点不完整".into());}
            if a.geometry.is_empty(){return Err("标注缺少绘制线段".into());}
            if a.kind!=DrawingAnnotationKind::HoleCenterline && a.text.trim().is_empty(){
                return Err("尺寸标注缺少原生数值文字".into());
            }
            b.include(mapped(input.view,a.anchor))?;
            for &p in &a.geometry{b.include(mapped(input.view,p))?;}
            label_reserve=label_reserve.max(a.text.chars().count() as f64*options.annotation_text_mm*0.7);
        }
        for dimension in native.iter().filter(|d|d.view==input.view){
            if input.backend!="Haecceity"{return Err("不能在备用投影中绘制原版 PMI".into());}
            for &point in dimension.polylines.iter().flatten(){b.include(mapped(input.view,point))?;}
        }
        for mark in centerlines.iter().filter(|m|m.view==input.view){
            if let Some(segment)=mark.axis_segment{
                if input.backend!="Haecceity"||mark.axis_evidence.is_empty()||!mark.axis_evidence.iter().all(|expected|
                    input.drawing.curves.iter().any(|c|crate::drawing_requirements::projection_row(c).ok().as_ref()==Some(expected))){
                    return Err("轴中心线缺少当前原版投影来源".into());
                }
                for p in segment{b.include(mapped(input.view,p))?;}
                continue;
            }
            if input.backend!="Haecceity"||mark.rim_ids.is_empty()||!mark.rim_ids.iter().all(|&id|input.drawing.curves.iter().any(|c|
                c.source==ProjectionSource::Edge(cad_ir::topology::TopologyId(id))&&!c.line_class.is_hidden()&&c.exact.is_some()&&
                    (mark.pitch_circle||crate::drawing_requirements::projection_row(c).ok().is_some_and(|row|circular_rim(&row,input.view,mark.centre,mark.radius)==Some(id))))){
                return Err("中心线缺少当前原版投影边".into());
            }
            for p in [[mark.centre[0]-mark.radius,mark.centre[1]-mark.radius],[mark.centre[0]+mark.radius,mark.centre[1]+mark.radius]]{b.include(mapped(input.view,p))?;}
        }
        bounds.push(b);
        view_margins.push((12.+label_reserve, 11.+options.annotation_text_mm));
    }
    if section_label.is_none() && ordered.len()>=3
        && ordered[0].0.view==ProjectionView::Front && ordered[1].0.view==ProjectionView::Top && ordered[2].0.view==ProjectionView::Right {
        // Alignment uses the union, not independent view centres: a shared
        // model X/Z coordinate maps to the same paper coordinate.
        let mut x=bounds[0];x.union_axis(bounds[1],0);
        bounds[0].min[0]=x.min[0];bounds[0].max[0]=x.max[0];
        bounds[1].min[0]=x.min[0];bounds[1].max[0]=x.max[0];
        let mut z=bounds[0];z.union_axis(bounds[2],1);
        bounds[0].min[1]=z.min[1];bounds[0].max[1]=z.max[1];
        bounds[2].min[1]=z.min[1];bounds[2].max[1]=z.max[1];
    }
    let left=if options.frame{options.binding_margin_mm}else{8.};let right=options.frame_margin_mm;
    let top=options.frame_margin_mm;let bottom=options.frame_margin_mm+if options.title_block{30.}else{0.};
    let grid=if section_label.is_some(){1}else{2};
    // Candidate arrangements: the classic 2x2 quadrants, plus (when an
    // isometric view exists) a 3-column variant that gives the free-floating
    // isometric its own column so it does not inflate a whole row and force a
    // smaller scale. Orthographic views keep their aligned columns / rows.
    let base_positions:Vec<(usize,usize)>=ordered.iter().map(|(_,col,row)|(*col,*row)).collect();
    let mut arrangements:Vec<(usize,usize,Vec<(usize,usize)>)>=vec![(grid,grid,base_positions.clone())];
    if section_label.is_none(){
        if let Some(iso)=ordered.iter().position(|(input,_,_)|input.view==ProjectionView::Isometric){
            for iso_row in [0usize,1]{
                let mut positions=base_positions.clone();
                positions[iso]=(2,iso_row);
                arrangements.push((3,2,positions));
            }
        }
    }
    let layout_for=|cols:usize,rows:usize,positions:&[(usize,usize)],scale:f64|{
        let needs:Vec<(usize,usize,f64,f64,f64,f64)>=ordered.iter().zip(&bounds).zip(&view_margins).zip(positions)
            .map(|((((_,_,_),b),(mx,my)),&(col,row))|(col,row,b.span(0),b.span(1),*mx,*my)).collect();
        allocate_view_grid(&needs,cols,rows,left,top,width-left-right,height-top-bottom,scale)
    };
    let mut chosen:Option<(f64,String,Vec<(usize,usize)>,(Vec<f64>,Vec<f64>,Vec<f64>,Vec<f64>))>=None;
    if let Some(ratio)=options.scale.ratio(){
        for (cols,rows,positions) in &arrangements{
            if let Some(layout)=layout_for(*cols,*rows,positions,ratio){
                chosen=Some((ratio,options.scale.label().to_string(),positions.clone(),layout));break;
            }
        }
        if chosen.is_none(){return Err(format!("比例 {} 无法放入当前图纸，请更改比例或图幅",options.scale.label()));}
    }else{
        'scale: for &(ratio,label) in &PREFERRED_SCALES{
            for (cols,rows,positions) in &arrangements{
                if let Some(layout)=layout_for(*cols,*rows,positions,ratio){
                    chosen=Some((ratio,label.to_string(),positions.clone(),layout));break 'scale;
                }
            }
        }
        if chosen.is_none(){return Err("自动比例超出支持范围 1:1000".into());}
    }
    let (scale,scale_label,positions,(col_x,col_w,row_y,row_h))=chosen.unwrap();
    if let Some(page)=preview.as_deref_mut(){
        page.size_mm=[width,height];
        page.scale_label=scale_label.clone();
        if options.frame{page.rectangle([left,top],[width-right,height-options.frame_margin_mm],options.frame_line_mm);}
    }
    let mut svg=format!(r#"<svg xmlns="http://www.w3.org/2000/svg" width="{width}mm" height="{height}mm" viewBox="0 0 {width} {height}" data-scale="{scale_label}"><rect width="100%" height="100%" fill="white"/>"#);
    if section_label.is_some()&&options.hatch{
        let spacing=options.hatch_spacing_mm;
        let angle=options.hatch_angle_deg;
        let _=write!(svg,r#"<defs><pattern id="section-hatch" patternUnits="userSpaceOnUse" width="{spacing}" height="{spacing}" patternTransform="rotate({angle})"><path d="M 0 0 V {spacing}" stroke="black" stroke-width="{}"/></pattern></defs>"#,options.thin_mm*0.65);
    }
    if options.frame{
        let _=write!(svg,r#"<rect x="{left}" y="{top}" width="{}" height="{}" fill="none" stroke="black" stroke-width="{}"/>"#,width-left-right,height-top-options.frame_margin_mm,options.frame_line_mm);
    }
    if options.title_block{
        let x=(width-right-180.).max(left);let y=height-options.frame_margin_mm-28.;
        let w=width-right-x;
        if let Some(page)=preview.as_deref_mut(){
            page.rectangle([x,y],[width-right,y+28.],0.35);
            for row in 1..4{let at=y+row as f64*7.;page.line(vec![[x,at],[width-right,at]],0.35,None,None);}
        }
        let _=write!(svg,r#"<g data-title-block="drafton" fill="none" stroke="black" stroke-width="0.35"><rect x="{x}" y="{y}" width="{w}" height="28"/>"#);
        for row in 1..4{let at=y+row as f64*7.;let _=write!(svg,r#"<path d="M {x} {at} H {}"/>"#,width-right);}
        svg.push_str("</g>");
        let projection=if section_label.is_some(){"剖视"}else if options.first_angle{"第一角法"}else{"第三角法"};
        let rows=[format!("{}  |  图号：{}",title,options.drawing_number),
            format!("{}  比例 {}  单位 mm  {}",projection,scale_label,options.paper.label()),
            format!("材料：{}  |  版本：{}",options.material,options.revision),
            format!("制图：{}  |  审核：{}",options.author,options.checker)];
        for (row,line) in rows.iter().enumerate(){
            if let Some(page)=preview.as_deref_mut(){page.labels.push(crate::drawing_workspace::PageLabel{position:[x+2.,y+3.5+row as f64*7.],text:line.clone(),centred:false,view:None,rotation_deg:0.0});}
            // Preserve the entire supplied field in the SVG text; use
            // textLength only when conservative glyph width exceeds the cell.
            let estimated=line.chars().map(|c|if c.is_ascii(){2.1}else{3.5}).sum::<f64>();
            let fit=if estimated>w-4.{format!(r#" textLength="{}" lengthAdjust="spacingAndGlyphs""#,w-4.)}else{String::new()};
            let _=write!(svg,r#"<text x="{}" y="{}" font-size="3.5" font-family="sans-serif"{fit}>{}</text>"#,x+2.,y+5.5+row as f64*7.,xml(line));
        }
    }
    let mut placed_bounds: Vec<[[f64;2];2]> = Vec::new();
    let mut view_placements: Vec<(Bounds, f64, f64, f64)> = Vec::new();
    for (view_index,((input,_,_),b)) in ordered.iter().zip(bounds).enumerate(){
        let (col,row)=positions[view_index];
        let cx=col_x[col]+col_w[col]*0.5;let cy=row_y[row]+row_h[row]*0.5;
        view_placements.push((b,cx,cy,scale));
        let map=|p:[f64;2]|{let p=mapped(input.view,p);[cx+(p[0]-b.midpoint(0))*scale,cy-(p[1]-b.midpoint(1))*scale]};
        let label=section_label.unwrap_or(input.view.label());
        let half_w=b.span(0)*scale*0.5;let half_h=b.span(1)*scale*0.5;
        placed_bounds.push([[cx-half_w,cy-half_h],[cx+half_w,cy+half_h]]);
        if let Some(page)=preview.as_deref_mut(){
            page.view_anchors.push([cx,cy]);
            page.view_bounds.push([[cx-half_w,cy-half_h],[cx+half_w,cy+half_h]]);
            page.begin_view(view_index);
            page.labels.push(crate::drawing_workspace::PageLabel{position:[cx,row_y[row]+3.],text:label.to_owned(),centred:true,view:Some(view_index),rotation_deg:0.0});
        }
        let _=write!(svg,r#"<g data-view="{}" data-hlr-backend="{}" data-view-index="{}" data-anchor-x="{cx:.6}" data-anchor-y="{cy:.6}"><text x="{}" y="{}" font-size="3.5" text-anchor="middle">{}</text>"#,xml(label),xml(input.backend),view_index,cx,row_y[row]+5.,xml(label));
        if let Some(section)=input.section{
            let state=if !options.hatch{"disabled"}else if section.hatch_refusal.is_some(){"refused-open-or-ambiguous"}else{"closed-evenodd"};
            let reason=section.hatch_refusal.as_deref().unwrap_or("");
            let _=write!(svg,r#"<g data-section-source="Haecceity" data-hatch-status="{state}" data-hatch-diagnostic="{}">"#,xml(reason));
            if options.hatch&&section.hatch_refusal.is_none(){
                if let Some(page)=preview.as_deref_mut(){
                    let rings=section.closed_loops.iter().map(|ring|ring.iter().copied().map(&map).collect::<Vec<_>>()).collect::<Vec<_>>();
                    page.hatch(&rings,options.hatch_spacing_mm,options.hatch_angle_deg,options.thin_mm*0.65)?;
                }
                let mut fills=String::new();
                for ring in &section.closed_loops{
                    for (i,&point) in ring.iter().enumerate(){let [x,y]=map(point);let _=write!(fills,"{} {x:.9} {y:.9} ",if i==0{"M"}else{"L"});}
                    fills.push_str("Z ");
                }
                // Even-odd is the original kernel's documented section-fill rule.
                // Nested bore loops remain empty; no hole or material inference here.
                let _=write!(svg,r##"<path d="{fills}" fill="url(#section-hatch)" fill-rule="evenodd" stroke="none"/>"##);
            }
            svg.push_str("</g>");
        }
        for c in input.drawing.curves.iter().filter(|c|visible(c.line_class,options)){
            if c.points.len()<2{continue;}
            let (path,representation,metadata)=svg_curve_path(&c.points,c.exact.as_ref(),scale,&map)?;
            let segments=c.source_segments.iter().map(|id|{let(k,n)=source(id.source);format!("{k}:{n}:{}",id.segment_index)}).collect::<Vec<_>>().join(" ");
            let exact_attr=metadata.map(|value|format!(" data-exact-mm=\"{}\"",xml(&value.to_string()))).unwrap_or_default();
            let ids=c.source_topology_ids.iter().map(|id|id.0.to_string()).collect::<Vec<_>>().join(" ");
            let kinds=c.source_entities.iter().map(|s|source(*s).0).collect::<Vec<_>>().join(",");
            let stroke=if matches!(c.line_class,DrawingLineClass::VisibleOutline|DrawingLineClass::VisibleSharp){options.outline_mm}else{options.thin_mm};
            let dash=if c.line_class.is_hidden(){format!(r#" stroke-dasharray="{} {}""#,options.hidden_dash_mm,options.hidden_gap_mm)}else{String::new()};
            if let Some(page)=preview.as_deref_mut(){
                page.line(c.points.iter().copied().map(&map).collect(),stroke,
                    c.line_class.is_hidden().then_some([options.hidden_dash_mm,options.hidden_gap_mm]),Some(c.source));
            }
            let _=write!(svg,r#"<path d="{path}" data-source-topology-ids="{ids}" data-source-kinds="{kinds}" data-source-segments="{segments}" data-rendering="{representation}"{exact_attr} fill="none" stroke="black" stroke-width="{stroke}"{dash}/>"#);
        }
        if let Some(section)=input.section{
            // section() returns contour traces without source indices. Keep them
            // distinct from project_section_with_origin()'s identified curves.
            for points in &section.paths{
                if let Some(page)=preview.as_deref_mut(){page.line(points.iter().copied().map(&map).collect(),options.outline_mm,None,None);}
                let (path,_,_)=svg_curve_path(points,None,scale,&map)?;
                let _=write!(svg,r#"<path d="{path}" data-section-outline="Haecceity" fill="none" stroke="black" stroke-width="{}"/>"#,options.outline_mm);
            }
        }
        for a in input.annotations.iter().filter(|a|show_annotation(a,options)){
            let (kind,id)=source(a.source);
            let related=a.related_sources.iter().map(|s|{let (k,id)=source(*s);format!("{k}:{id}")}).collect::<Vec<_>>().join(" ");
            let dash=if a.kind==DrawingAnnotationKind::HoleCenterline{r#" stroke-dasharray="6 1.5 1 1.5""#}else{""};
            let _=write!(svg,r#"<g data-annotation="{}" data-source="{kind}:{id}" data-related="{}">"#,xml(a.kind.label()),xml(&related));
            for pair in a.geometry.chunks_exact(2){let [x1,y1]=map(pair[0]);let [x2,y2]=map(pair[1]);let _=write!(svg,r#"<line x1="{x1:.6}" y1="{y1:.6}" x2="{x2:.6}" y2="{y2:.6}" stroke="black" stroke-width="{}"{dash}/>"#,options.thin_mm);}
            if !a.text.is_empty(){let [x,y]=map(a.anchor);let _=write!(svg,r#"<text x="{x:.6}" y="{y:.6}" text-anchor="middle" font-family="sans-serif" font-size="{}">{}</text>"#,options.annotation_text_mm,xml(&a.text));}
            svg.push_str("</g>");
        }
        for mark in centerlines.iter().filter(|m|m.view==input.view){
            let [x,y]=map(mark.centre);
            let radius=mark.radius*scale;
            let source=match (mark.rim_ids.as_slice(),mark.face_ids.as_slice()) {
                ([id],_)=>Some(ProjectionSource::Edge(cad_ir::topology::TopologyId(*id))),
                ([],[id])=>Some(ProjectionSource::Face(cad_ir::topology::TopologyId(*id))),
                _=>None,
            };
            let faces=mark.face_ids.iter().map(u64::to_string).collect::<Vec<_>>().join(" ");
            let rims=mark.rim_ids.iter().map(u64::to_string).collect::<Vec<_>>().join(" ");
            let kind=if mark.axis_segment.is_some(){"axis"}else if mark.pitch_circle{"pitch_circle"}else{"cross"};
            let _=write!(svg,r#"<g data-native-centerline="{kind}" data-source-id="{}" data-face-ids="{faces}" data-rim-edge-ids="{rims}" fill="none" stroke="black" stroke-width="{}" stroke-dasharray="6 1.5 1 1.5">"#,xml(&mark.id),options.thin_mm);
            if let Some(segment)=mark.axis_segment{
                let [a,b]=segment.map(|p|map(p));
                let length=(b[0]-a[0]).hypot(b[1]-a[1]);
                if !length.is_finite()||length<=0.{return Err("轴中心线图纸长度无效".into());}
                let dx=(b[0]-a[0])*1.5/length;let dy=(b[1]-a[1])*1.5/length;
                if let Some(page)=preview.as_deref_mut(){page.line(vec![[a[0]-dx,a[1]-dy],[b[0]+dx,b[1]+dy]],options.thin_mm,Some([6.,1.5]),source);}
                let _=write!(svg,r#"<path d="M {:.9} {:.9} L {:.9} {:.9}"/>"#,a[0]-dx,a[1]-dy,b[0]+dx,b[1]+dy);
            }else if mark.pitch_circle{
                if let Some(page)=preview.as_deref_mut(){
                    let points=(0..=128).map(|i|{let t=i as f64*std::f64::consts::TAU/128.;[x+radius*t.cos(),y+radius*t.sin()]}).collect();
                    page.line(points,options.thin_mm,Some([6.,1.5]),source);
                }
                let _=write!(svg,r#"<circle cx="{x:.9}" cy="{y:.9}" r="{radius:.9}"/>"#);
            }else{
                let r=radius+1.5;
                if let Some(page)=preview.as_deref_mut(){
                    page.line(vec![[x-r,y],[x+r,y]],options.thin_mm,Some([6.,1.5]),source);
                    page.line(vec![[x,y-r],[x,y+r]],options.thin_mm,Some([6.,1.5]),source);
                }
                let _=write!(svg,r#"<path d="M {:.9} {y:.9} H {:.9} M {x:.9} {:.9} V {:.9}"/>"#,x-r,x+r,y-r,y+r);
            }
            svg.push_str("</g>");
        }
        for dimension in native.iter().filter(|d|d.view==input.view){
            let ids=dimension.face_ids.iter().map(u64::to_string).collect::<Vec<_>>().join(" ");
            let source=match dimension.face_ids.as_slice(){
                [id]=>Some(ProjectionSource::Face(cad_ir::topology::TopologyId(*id))),
                _=>None,
            };
            let id_kind=if dimension.reference_only{"data-reference-id"}else{"data-requirement-id"};
            let combined=if dimension.claim_ids.len()>1{format!(" data-requirement-ids=\"{}\"",xml(&dimension.claim_ids.join(" ")))}else{String::new()};
            let label=options.style.format_text(&dimension.text,dimension.reference_only);
            let paper_polylines:Vec<Vec<[f64;2]>>=dimension.polylines.iter().map(|line|line.iter().map(|&p|map(p)).collect()).collect();
            let split=split_native_dimension(&paper_polylines);
            let _=write!(svg,r#"<g data-native-pmi="Haecceity" {id_kind}="{}"{combined} data-face-ids="{}" aria-label="{}">"#,
                xml(&dimension.id),ids,xml(&label));
            for points in &split.geometry{
                if let Some(page)=preview.as_deref_mut(){page.line(points.clone(),options.annotation_stroke_mm,None,source);}
                let (path,_,_)=svg_curve_path(points,None,1.,|p|p)?;
                let _=write!(svg,r#"<path d="{path}" fill="none" stroke="black" stroke-width="{}"/>"#,options.annotation_stroke_mm);
            }
            if let Some((center,vertical))=split.text_anchor{
                let [tx,ty]=center;
                let height=options.annotation_text_mm;
                let rotation=if vertical{-90.0}else{0.0};
                if let Some(page)=preview.as_deref_mut(){
                    page.labels.push(crate::drawing_workspace::PageLabel{position:[tx,ty],text:label.clone(),centred:true,view:Some(view_index),rotation_deg:rotation});
                }
                let transform=if vertical{format!(r#" transform="rotate(-90 {tx:.6} {ty:.6})""#)}else{String::new()};
                let _=write!(svg,r#"<text x="{tx:.6}" y="{ty:.6}" text-anchor="middle" dominant-baseline="central" font-family="sans-serif" font-size="{height}"{transform}>{}</text>"#,xml(&label));
            }
            svg.push_str("</g>");
        }
        svg.push_str("</g>");
        if let Some(page)=preview.as_deref_mut(){page.end_view();}
    }
    let view_kinds: Vec<ProjectionView> = ordered.iter().map(|(input,_,_)| input.view).collect();
    draw_annotation_extras(&mut svg,&mut preview,options,title,&placed_bounds);
    draw_scheme_extras(&mut svg,&mut preview,options,&placed_bounds,&view_placements,&view_kinds,centerlines);
    svg.push_str("</svg>");
    Ok(svg)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::drawing_engine::DrawingCurve;
    use cad_ir::topology::TopologyId;
    fn view(kind:ProjectionView)->DrawingView{
        let edge=ProjectionSource::Edge(TopologyId(7));
        let curve=DrawingCurve{source:edge,source_topology_ids:vec![TopologyId(7)],source_entities:vec![edge],
            view:kind,line_class:DrawingLineClass::VisibleSharp,points:vec![[0.,0.],[20.,10.]],exact:None,source_segments:vec![],original_segment_count:1};
        let mut hidden=curve.clone();hidden.line_class=DrawingLineClass::HiddenSharp;
        DrawingView{view:Some(kind),curves:vec![curve,hidden],..Default::default()}
    }
    #[test]
    fn centre_mark_keeps_native_stage_and_global_projection_identity(){
        let view=ProjectionView::Top;
        let (toward,up)=view.camera();
        let centre=quiddity::kernel::hlr::View::new(toward,up).unwrap().map([0.,0.,0.]);
        let row=serde_json::json!({"view":view.label(),"source_kind":"edge","hidden":false,"topology_id":17,
            "exact":{"type":"conic","centre":centre,"radii":[3.,3.],"t0":0.,"t1":std::f64::consts::TAU}});
        let site=serde_json::json!({"axis_point_mm":[0.,0.,0.],"axis_direction":toward,"axis_radius_mm":3.,"site_face_topology_id":8});
        let binding=serde_json::json!({"face_topology_ids":[8],"boundary_edge_topology_ids":[17],"projection_candidates":[row.clone()]});
        let mark=centre_mark("native-bore",view,&site,&binding,&[row.clone()]).unwrap();
        assert_eq!(mark.face_ids,vec![8]);
        assert_eq!(mark.rim_ids,vec![17]);
        assert_eq!(centerline_report(&[mark])["count"],1);
        assert!(centre_mark("native-bore",view,&site,&binding,&[]).is_none());
        let mut stale=binding.clone();stale["face_topology_ids"]=serde_json::json!([9]);
        assert!(centre_mark("native-bore",view,&site,&stale,&[row.clone()]).is_none());
        stale=binding;stale["boundary_edge_topology_ids"]=serde_json::json!([18]);
        assert!(centre_mark("native-bore",view,&site,&stale,&[row]).is_none());
    }
    #[test]
    fn native_depth_axis_requires_true_size_and_current_cut_stage(){
        let view=ProjectionView::Top;
        let (toward,_)=view.camera();
        let axis=[1.,0.,0.];
        let row=serde_json::json!({"axis_point_mm":[0.,0.,0.],"axis_direction":axis,"axis_radius_mm":2.,
            "nominal":10.,"witnesses_mm":[[0.,2.,0.],[10.,2.,0.]],"stage_face_topology_ids":[8]});
        let projection=serde_json::json!({"view":view.label(),"source_kind":"face","topology_id":8,
            "exact":{"type":"line","start":[0.,2.],"end":[10.,2.]},"hidden":false,"line_class":"VisibleSharp","segment_index":0});
        let binding=serde_json::json!({"face_topology_ids":[8],"boundary_edge_topology_ids":[],"projection_candidates":[projection.clone()]});
        let section=serde_json::json!({"origin_mm":[0.,0.,0.],"normal":toward.map(|v|-v),"cut_face_topology_ids":[8]});
        let mark=depth_axis_mark("depth",view,&row,&binding,&[projection.clone()],&section).unwrap();
        assert!(mark.section_only);
        assert!(mark.axis_segment.is_some());
        assert_eq!(centerline_report(&[mark])["marks"][0]["kind"],"axis");
        let mut stale=section.clone();stale["cut_face_topology_ids"]=serde_json::json!([9]);
        assert!(depth_axis_mark("depth",view,&row,&binding,&[projection.clone()],&stale).is_none());
        let mut stale=row.clone();stale["nominal"]=serde_json::json!(9.);
        assert!(depth_axis_mark("depth",view,&stale,&binding,&[projection.clone()],&section).is_none());
        stale=row.clone();stale["axis_direction"]=serde_json::json!(toward);
        assert!(depth_axis_mark("depth",view,&stale,&binding,&[projection.clone()],&section).is_none());
        assert!(depth_axis_mark("depth",view,&row,&binding,&[],&section).is_none());
    }
    #[test]
    fn centre_mark_requires_native_full_visible_rim(){
        let view=ProjectionView::Top;
        let mut row=serde_json::json!({"view":view.label(),"source_kind":"edge","hidden":false,"topology_id":17,
            "exact":{"type":"conic","centre":[4.,5.],"radii":[3.,3.],"t0":0.,"t1":std::f64::consts::TAU}});
        assert_eq!(circular_rim(&row,view,[4.,5.],3.),Some(17));
        assert!(circular_rim(&row,view,[4.,6.],3.).is_none());
        assert!(circular_rim(&row,view,[4.,5.],2.).is_none());
        row["hidden"]=serde_json::json!(true);
        assert!(circular_rim(&row,view,[4.,5.],3.).is_none());
        row["hidden"]=serde_json::json!(false);
        row["exact"]["t1"]=serde_json::json!(std::f64::consts::PI);
        assert!(circular_rim(&row,view,[4.,5.],3.).is_none());
        row["exact"]["t1"]=serde_json::json!(std::f64::consts::TAU);
        row["exact"]["radii"]=serde_json::json!([3.,2.]);
        assert!(circular_rim(&row,view,[4.,5.],3.).is_none());
    }
    #[test]
    fn view_grid_allocates_room_by_need_and_keeps_alignment(){
        // Two views side by side: a tall thin one and a wide one. Equal quarter
        // cells would reject the wide view; the need-based grid accepts it and
        // fills the whole drawing area.
        let needs=[(0,0,10.,90.,5.,5.),(1,0,95.,10.,5.,5.)];
        let (col_x,col_w,row_y,row_h)=allocate_view_grid(&needs,2,1,10.,10.,200.,100.,1.).unwrap();
        assert!((col_x[0]-10.).abs()<1e-9);
        assert!((col_w.iter().sum::<f64>()-200.).abs()<1e-9);
        assert!((row_y[0]-10.).abs()<1e-9);
        assert!((row_h[0]-100.).abs()<1e-9);
        assert!(col_w[0] < col_w[1], "the wide view column gets more room");
        // Stacked views: tall rows get more height than short rows and stay contiguous.
        let stacked=[(0,0,40.,100.,5.,5.),(0,1,40.,20.,5.,5.)];
        let (_,_,row_y2,row_h2)=allocate_view_grid(&stacked,1,2,0.,0.,200.,160.,1.).unwrap();
        assert!(row_h2[0] > row_h2[1]);
        assert!((row_h2.iter().sum::<f64>()-160.).abs()<1e-9);
        assert!((row_y2[1]-(row_y2[0]+row_h2[0])).abs()<1e-9);
        // Does not fit: returns None instead of squeezing views together.
        assert!(allocate_view_grid(&needs,2,1,10.,10.,110.,100.,1.).is_none());
        assert!(allocate_view_grid(&needs,2,1,10.,10.,200.,90.,1.).is_none());
    }
    #[test]
    fn paper_settings_change_actual_svg_and_keep_source_ids(){
        let views=ProjectionView::ALL.map(view);
        let inputs:Vec<_>=views.iter().map(|v|SheetInput{view:v.view.unwrap(),drawing:v,annotations:&[],backend:"Haecceity",section:None}).collect();
        let mut options=SheetOptions{paper:Paper::A4,scale:SheetScale::One,hidden:false,isometric:false,..Default::default()};
        let svg=export_svg(&inputs,&options,"A&B",None).unwrap();
        assert!(svg.contains("width=\"297mm\""));
        assert!(svg.contains("data-scale=\"1:1\""));
        assert!(svg.contains("A&amp;B"));
        assert!(svg.contains("data-source-topology-ids=\"7\""));
        assert!(!svg.contains("stroke-dasharray"));
        assert!(!svg.contains("等轴测"));
        options.scale=SheetScale::Ten;
        assert!(export_svg(&inputs,&options,"",None).is_err());
    }
    #[test]
    fn omitted_views_are_left_off_the_sheet(){
        let views=ProjectionView::ALL.map(view);
        let inputs:Vec<_>=views.iter().map(|v|SheetInput{view:v.view.unwrap(),drawing:v,annotations:&[],backend:"Haecceity",section:None}).collect();
        let mut options=SheetOptions{paper:Paper::A4,scale:SheetScale::One,hidden:false,isometric:true,..Default::default()};
        options.omit_views=vec!["右视图".into(),"等轴测".into()];
        let svg=export_svg(&inputs,&options,"T",None).unwrap();
        assert!(!svg.contains("data-view=\"右视图\""),"{svg}");
        assert!(!svg.contains("data-view=\"等轴测\""));
        assert!(svg.contains("data-view=\"主视图\""));
        assert!(svg.contains("data-view=\"俯视图\""));
        assert_eq!(svg.matches("data-view-index=\"").count(),2);
    }
    #[test]
    fn original_feature_reference_is_separate_from_required_pmi(){
        let view=ProjectionView::Top.label();
        let report=serde_json::json!({"required":[],"native_pmi_placement":[],"native_pmi_placed_count":0,
            "conveyed":[{"id":"deferred:slots:1","by":[],"why":"deferred: owned by slots"}],
            "projection_index":[{"view":view,"hidden":false}],
            "native_feature_reference_bindings":[{"reference_id":"ref:slots/0","record_id":"slots/0","deferred_id":"deferred:slots:1",
                "text":"SLOT W 6 L 20 REF","binding":{"face_topology_ids":[7]},
                "sites":[{"binding":{"face_topology_ids":[7],"projection_candidates":[{"view":view,"hidden":false}]}}]}],
            "native_feature_reference_placement":[{"reference_id":"ref:slots/0","record_id":"slots/0","deferred_id":"deferred:slots:1",
                "status":"native_reference_placed","view":view,"text":"SLOT W 6 L 20 REF","face_topology_ids":[7],
                "site_face_topology_id":7,"site_mm":[1.,2.,3.],"polylines_mm":[[[0.,0.],[1.,1.]]]}],
            "native_feature_reference_placed_count":1});
        assert!(native_dimensions(&report).unwrap().is_empty());
        let mut stale=report.clone();
        stale["projection_index"]=serde_json::json!([]);
        assert!(native_reference_dimensions(&stale).is_err());
        let mut stale=report.clone();
        stale["native_feature_reference_bindings"][0]["sites"][0]["binding"]["face_topology_ids"]=serde_json::json!([7,8]);
        assert!(native_reference_dimensions(&stale).is_err());
        let refs=native_reference_dimensions(&report).unwrap();
        assert_eq!(refs.len(),1);
        assert!(refs[0].reference_only);
        let mut bad=report.clone();
        bad["conveyed"][0]["by"]=serde_json::json!(["manufacturing/size"]);
        assert!(native_reference_dimensions(&bad).is_err());
        let mut bad=report.clone();
        bad["native_feature_reference_placement"][0]["site_face_topology_id"]=serde_json::json!(9);
        assert!(native_reference_dimensions(&bad).is_err());
        let mut bad=report.clone();
        bad["native_feature_reference_placement"][0]["text"]=serde_json::json!("SLOT W 6 L 20");
        assert!(native_reference_dimensions(&bad).is_err());
    }
    #[test]
    fn title_frame_hidden_line_and_scale_settings_reach_svg(){
        let views=ProjectionView::ALL.map(view);
        let inputs:Vec<_>=views.iter().map(|v|SheetInput{view:v.view.unwrap(),drawing:v,annotations:&[],backend:"Haecceity",section:None}).collect();
        let mut options=SheetOptions{paper:Paper::A4,scale:SheetScale::TwoHundredth,material:"S&<".into(),
            checker:"审核 A".into(),revision:"B".into(),binding_margin_mm:25.,frame_margin_mm:12.,
            frame_line_mm:0.7,hidden_dash_mm:4.,hidden_gap_mm:2.,..Default::default()};
        let svg=export_svg(&inputs,&options,"test",None).unwrap();
        assert!(svg.contains("data-scale=\"1:200\""));
        assert!(svg.contains("x=\"25\" y=\"12\""));
        assert!(svg.contains("stroke-width=\"0.7\""));
        assert!(svg.contains("stroke-dasharray=\"4 2\""));
        assert!(svg.contains("S&amp;&lt;"));
        assert!(svg.contains("审核 A"));
        assert!(svg.contains("版本：B"));
        options.hidden_gap_mm=f64::NAN;
        assert!(export_svg(&inputs,&options,"test",None).is_err());
    }
    #[test]
    fn native_dimension_plan_is_embedded_without_inventing_anchors(){
        let inventory=serde_json::json!({
            "schema":"drafton.quiddity-dimension-requirements.v1","geometry_id":7,
            "status":"draft_requirements_not_final_dimensions","dimension_anchor_status":"not_resolved",
            "required":[{"id":"A&B<1","nominal":12.5}],"conveyed":[{"why":"bottom is unknown"}]
        });
        let svg=attach_native_dimension_plan("<svg></svg>".into(),&inventory,7).unwrap();
        assert!(svg.contains("A&amp;B&lt;1"));
        assert!(svg.contains("bottom is unknown"));
        assert!(svg.contains("unplaced-native-requirements"));
        assert!(!svg.contains("<line"));
        assert!(attach_native_dimension_plan(svg,&inventory,7).is_err());
        assert!(attach_native_dimension_plan("<svg></svg>".into(),&inventory,8).is_err());
    }
    #[test]
    fn native_pmi_strokes_are_rendered_once_with_identity(){
        let views=ProjectionView::ALL.map(view);
        let inputs:Vec<_>=views.iter().map(|v|SheetInput{view:v.view.unwrap(),drawing:v,annotations:&[],backend:"Haecceity",section:None}).collect();
        let plan=serde_json::json!({
            "required":[{"id":"location/1","nominal":20.}],
            "native_pmi_placed_count":1,
            "native_pmi_placement":[{"requirement_id":"location/1","status":"native_linear_placed","view":ProjectionView::Front.label(),
                "nominal":20.,"text":"20","face_topology_ids":[11,12],"polylines_mm":[[[0.,15.],[20.,15.]]]}]
        });
        let native=native_dimensions(&plan).unwrap();
        let options=SheetOptions{annotations:true,..Default::default()};
        let svg=export_svg_with_native(&inputs,&options,"test",None,&native).unwrap();
        assert_eq!(svg.matches("data-native-pmi=\"Haecceity\"").count(),1);
        assert!(svg.contains("data-requirement-id=\"location/1\""));
        assert!(svg.contains("data-face-ids=\"11 12\""));
        assert!(!svg.contains(">20</text>"));
        let mut stale=plan.clone();
        stale["native_pmi_placement"][0]["nominal"]=serde_json::json!(21.);
        assert!(native_dimensions(&stale).is_err());
    }
    #[test]
    fn native_pmi_rejects_duplicate_requirements_and_invalid_nominals(){
        let mut report=serde_json::json!({"required":[{"id":"length","nominal":20.}],"native_pmi_placed_count":1,
            "native_pmi_placement":[{"requirement_id":"length","status":"native_linear_placed","view":ProjectionView::Front.label(),
                "nominal":20.,"text":"20","face_topology_ids":[1,2],"polylines_mm":[[[0.,0.],[20.,0.]]]}]});
        assert!(native_dimensions(&report).is_ok());
        let mut duplicate=report.clone();
        let req=duplicate["required"][0].clone();
        let row=duplicate["native_pmi_placement"][0].clone();
        duplicate["required"].as_array_mut().unwrap().push(req);
        duplicate["native_pmi_placement"].as_array_mut().unwrap().push(row);
        duplicate["native_pmi_placed_count"]=serde_json::json!(2);
        assert!(native_dimensions(&duplicate).is_err());
        for nominal in [serde_json::Value::Null,serde_json::json!("20"),serde_json::json!(-20.)]{
            report["required"][0]["nominal"]=nominal.clone();
            report["native_pmi_placement"][0]["nominal"]=nominal;
            assert!(native_dimensions(&report).is_err());
        }
    }
    #[test]
    fn single_bore_pmi_keeps_one_face_and_original_notation(){
        let report=serde_json::json!({"required":[{"id":"bore/1","nominal":8.}],
            "requirement_links":[{"requirement_id":"bore/1","links":{"role":"bore.diameter"},"native_stage_binding":{"face_topology_ids":[7],"record_id":"holes/0"}}],
            "native_pmi_placed_count":1,"native_pmi_placement":[
                {"requirement_id":"bore/1","status":"native_diameter_placed","view":ProjectionView::Top.label(),
                "nominal":8.,"text":"⌀8","role":"bore.diameter","placement_family":"hole","record_id":"holes/0","face_topology_ids":[7],"site_face_topology_id":7,"polylines_mm":[[[0.,0.],[1.,1.]]]}
            ]});
        let native=native_dimensions(&report).unwrap();
        assert_eq!(native[0].face_ids,vec![7]);
        assert_eq!(native[0].text,"⌀8");
        let mut bad=report.clone();
        bad["native_pmi_placement"][0]["face_topology_ids"]=serde_json::json!([7,8]);
        assert!(native_dimensions(&bad).is_err());
        let mut stale=report.clone();stale["native_pmi_placement"][0]["record_id"]=serde_json::json!("holes/1");
        assert!(native_dimensions(&stale).is_err());
        let mut split=report.clone();
        split["requirement_links"][0]["native_stage_binding"]["face_topology_ids"]=serde_json::json!([7,8]);
        split["native_pmi_placement"][0]["face_topology_ids"]=serde_json::json!([8,7]);
        assert!(native_dimensions(&split).is_ok());
        split["native_pmi_placement"][0]["site_face_topology_id"]=serde_json::json!(9);
        assert!(native_dimensions(&split).is_err());
    }
    #[test]
    fn pattern_pitch_pmi_rejects_wrong_intervals_and_member_pair(){
        let view=ProjectionView::Top.label();
        let report=serde_json::json!({"required":[{"id":"pattern/pitch","nominal":20.,"pattern":{"pitch":{"intervals":2}},"covers":["a","b","c"]}],
            "requirement_links":[{"requirement_id":"pattern/pitch","nominal_consistent_views":[view],
                "native_pitch_binding":{"pattern_id":"pattern[a,b,c]","pattern_record_id":"hole_patterns/0","intervals":2,"members":{"a":"holes/0","b":"holes/1","c":"holes/2"},
                    "from_feature":"a","to_feature":"b","from":{"face_topology_ids":[1]},"to":{"face_topology_ids":[2]}}}],
            "native_pmi_placed_count":1,"native_pmi_placement":[{"requirement_id":"pattern/pitch","status":"native_pattern_pitch_placed",
                "view":view,"nominal":20.,"text":"20 PITCH (2 INTERVALS)","face_topology_ids":[1,2],"witness_face_topology_ids":[1,2],
                "pattern_id":"pattern[a,b,c]","pattern_record_id":"hole_patterns/0","intervals":2,"witnesses_mm":[[0.,0.,0.],[20.,0.,0.]],"polylines_mm":[[[0.,0.],[20.,0.]]]}]});
        assert!(native_dimensions(&report).is_ok());
        let mut bad=report.clone();
        bad["native_pmi_placement"][0]["intervals"]=serde_json::json!(3);
        assert!(native_dimensions(&bad).is_err());
        let mut bad=report.clone();
        bad["native_pmi_placement"][0]["witness_face_topology_ids"]=serde_json::json!([2,1]);
        assert!(native_dimensions(&bad).is_err());
        let mut bad=report.clone();
        bad["requirement_links"][0]["native_pitch_binding"]["to_feature"]=serde_json::json!("unrelated");
        assert!(native_dimensions(&bad).is_err());
        let mut bad=report.clone();
        bad["native_pmi_placement"][0]["pattern_record_id"]=serde_json::json!("hole_patterns/1");
        assert!(native_dimensions(&bad).is_err());
        let mut bad=report.clone();
        bad["requirement_links"][0]["native_pitch_binding"]["members"]["b"]=serde_json::json!("holes/0");
        assert!(native_dimensions(&bad).is_err());
    }
    #[test]
    fn countersink_pmi_rejects_wrong_quantity_or_hidden_rim(){
        let view=ProjectionView::Top.label();
        let report=serde_json::json!({"required":[{"id":"csink/d","nominal":12.}],
            "requirement_links":[{"requirement_id":"csink/d","links":{"role":"countersink.diameter"},
                "native_cone_binding":{"record_id":"holes/0","quantity":"major_rim_diameter_mm","native_payload":{"major_diameter":12.,"included_angle":90.},
                    "binding":{"face_topology_ids":[4],"boundary_edge_topology_ids":[8,9],
                        "projection_candidates":[{"source_kind":"edge","topology_id":8,"view":view,"hidden":false,"exact":{"type":"conic"}}]}}}],
            "native_pmi_placed_count":1,"native_pmi_placement":[{"requirement_id":"csink/d","status":"native_countersink_placed",
                "view":view,"nominal":12.,"text":"CSK ⌀12","role":"countersink.diameter","quantity":"major_rim_diameter_mm",
                "record_id":"holes/0","face_topology_ids":[4],"rim_edge_topology_id":8,"site_mm":[1.,2.,3.],
                "polylines_mm":[[[0.,0.],[1.,1.]]]}]});
        assert!(native_dimensions(&report).is_ok());
        let mut stale=report.clone();
        stale["native_pmi_placement"][0]["rim_edge_topology_id"]=serde_json::json!(9);
        assert!(native_dimensions(&stale).is_err());
        let mut hidden=report.clone();
        hidden["requirement_links"][0]["native_cone_binding"]["binding"]["projection_candidates"][0]["hidden"]=serde_json::json!(true);
        assert!(native_dimensions(&hidden).is_err());
        let mut wrong=report.clone();
        wrong["native_pmi_placement"][0]["quantity"]=serde_json::json!("included_cone_angle_deg");
        assert!(native_dimensions(&wrong).is_err());
    }
    #[test]
    fn bore_axis_location_retains_verified_reference_and_witness(){
        let view=ProjectionView::Top.label();
        let report=serde_json::json!({"required":[{"id":"axis/1","nominal":10.}],
            "requirement_links":[{"requirement_id":"axis/1","nominal_consistent_views":[view],
                "native_axis_location_binding":{"record_id":"holes/0","from":{"face_topology_ids":[1]},"to":{"face_topology_ids":[2]}}}],
            "native_pmi_placed_count":1,"native_pmi_placement":[{"requirement_id":"axis/1","status":"native_axis_location_placed",
                "view":view,"nominal":10.,"text":"10","face_topology_ids":[1,2],"witness_face_topology_ids":[1,2],
                "witnesses_mm":[[0.,0.,0.],[10.,0.,0.]],"polylines_mm":[[[0.,0.],[10.,0.]]]}]});
        assert!(native_dimensions(&report).is_ok());
        let mut stale=report.clone();
        stale["native_pmi_placement"][0]["witness_face_topology_ids"]=serde_json::json!([2,1]);
        assert!(native_dimensions(&stale).is_err());
        let mut stale=report.clone();
        stale["requirement_links"][0]["native_axis_location_binding"]["to"]["face_topology_ids"]=serde_json::json!([3]);
        assert!(native_dimensions(&stale).is_err());
        let mut stale=report.clone();
        stale["requirement_links"][0]["nominal_consistent_views"]=serde_json::json!([]);
        assert!(native_dimensions(&stale).is_err());
    }
    #[test]
    fn native_line_pattern_first_member_is_not_a_group_centre(){
        let view=ProjectionView::Top.label();
        let first=serde_json::json!({"pattern_id":"pattern[a,b]","pattern_record_id":"hole_patterns/0",
            "feature":"a","members":{"a":"holes/0","b":"holes/1"}});
        let report=serde_json::json!({"required":[{"id":"axis/1","nominal":10.,"pattern":"first_member","covers":["a","b"]}],
            "requirement_links":[{"requirement_id":"axis/1","links":{"to_feature":"a"},"nominal_consistent_views":[view],
                "native_axis_location_binding":{"record_id":"holes/0","from":{"face_topology_ids":[1]},"to":{"face_topology_ids":[2]},"first_member":first.clone()}}],
            "native_pmi_placed_count":1,"native_pmi_placement":[{"requirement_id":"axis/1","status":"native_axis_location_placed",
                "view":view,"nominal":10.,"text":"10","face_topology_ids":[1,2],"witness_face_topology_ids":[1,2],
                "first_member":first,"witnesses_mm":[[0.,0.,0.],[10.,0.,0.]],"polylines_mm":[[[0.,0.],[10.,0.]]]}]});
        assert!(native_dimensions(&report).is_ok());
        let mut wrong=report.clone();wrong["native_pmi_placement"][0]["first_member"]["feature"]=serde_json::json!("b");
        assert!(native_dimensions(&wrong).is_err());
        let mut wrong=report.clone();wrong["required"][0]["covers"]=serde_json::json!(["a","c"]);
        assert!(native_dimensions(&wrong).is_err());
        let mut wrong=report;wrong["required"][0]["pattern"]=serde_json::json!("centre");
        assert!(native_dimensions(&wrong).is_err());
    }
    #[test]
    fn native_bolt_circle_is_one_virtual_diameter_not_three_bore_sizes(){
        let view=ProjectionView::Top.label();
        let report=serde_json::json!({"required":[{"id":"bolt/pcd","nominal":40.,"count":1,"covers":["a","b","c"]}],
            "requirement_links":[{"requirement_id":"bolt/pcd","links":{"role":"bolt_circle.diameter"},
                "native_bolt_circle_binding":{"pattern_id":"pattern[a,b,c]","record_id":"hole_patterns/0","diameter_mm":40.,
                    "centre_source_mm":[0.,0.,0.],"member_record_ids":["holes/0","holes/1","holes/2"]},
                "native_group_members":[{"feature":"a","record_id":"holes/0","visible_views":[view],"binding":{"face_topology_ids":[7]}},
                    {"feature":"b","record_id":"holes/1","visible_views":[view],"binding":{"face_topology_ids":[8]}},
                    {"feature":"c","record_id":"holes/2","visible_views":[view],"binding":{"face_topology_ids":[9]}}]}],
            "native_pmi_placed_count":1,"native_pmi_placement":[{"requirement_id":"bolt/pcd",
                "status":"native_bolt_circle_placed","view":view,"nominal":40.,"count":1,"role":"bolt_circle.diameter","text":"PCD ⌀40",
                "pattern_id":"pattern[a,b,c]","pattern_record_id":"hole_patterns/0","centre_source_mm":[0.,0.,0.],
                "face_topology_ids":[7,8,9],"member_sites":[{"feature":"a","site_face_topology_id":7,"site_mm":[1.,0.,0.]},
                    {"feature":"b","site_face_topology_id":8,"site_mm":[2.,0.,0.]},{"feature":"c","site_face_topology_id":9,"site_mm":[3.,0.,0.]}],
                "polylines_mm":[[[0.,0.],[1.,1.]]]}]});
        assert!(native_dimensions(&report).is_ok());
        let mut duplicate=report.clone();
        duplicate["requirement_links"][0]["native_bolt_circle_binding"]["member_record_ids"]=serde_json::json!(["holes/0","holes/0","holes/2"]);
        assert!(native_dimensions(&duplicate).is_err());
        let mut invalid=report.clone();
        invalid["native_pmi_placement"][0]["count"]=serde_json::json!(3);
        assert!(native_dimensions(&invalid).is_err());
        let mut invalid=report.clone();
        invalid["native_pmi_placement"][0]["centre_source_mm"]=serde_json::json!([1.,0.,0.]);
        assert!(native_dimensions(&invalid).is_err());
        let mut invalid=report.clone();
        invalid["requirement_links"][0]["native_group_members"][0]["record_id"]=serde_json::json!("holes/99");
        assert!(native_dimensions(&invalid).is_err());
    }
    #[test]
    fn counted_bore_pmi_rejects_wrong_member_count_or_unseen_mouth(){
        let view=ProjectionView::Top.label();
        let report=serde_json::json!({"required":[{"id":"group/bore","nominal":8.,"count":2,"covers":["a","b"]}],
            "requirement_links":[{"requirement_id":"group/bore","links":{"role":"bore.diameter"},"native_group_members":[
                {"feature":"a","visible_views":[view],"binding":{"face_topology_ids":[7,8]}},
                {"feature":"b","visible_views":[view],"binding":{"face_topology_ids":[9]}}]}],
            "native_pmi_placed_count":1,"native_pmi_placement":[{"requirement_id":"group/bore",
                "status":"native_group_diameter_placed","view":view,"nominal":8.,"count":2,"role":"bore.diameter",
                "text":"2× ⌀8","face_topology_ids":[7,8,9],"member_sites":[
                    {"feature":"a","site_face_topology_id":8,"site_mm":[0.,0.,0.]},
                    {"feature":"b","site_face_topology_id":9,"site_mm":[1.,2.,0.]}],
                "polylines_mm":[[[0.,0.],[1.,1.]]]}]});
        let native=native_dimensions(&report).unwrap();
        assert_eq!(native[0].text,"2× ⌀8");
        assert_eq!(native[0].face_ids,vec![7,8,9]);
        for (key,value) in [("count",serde_json::json!(3)),("face_topology_ids",serde_json::json!([7,9]))]{
            let mut stale=report.clone();
            stale["native_pmi_placement"][0][key]=value;
            assert!(native_dimensions(&stale).is_err());
        }
        let mut stale=report.clone();
        stale["native_pmi_placement"][0]["member_sites"][1]["site_face_topology_id"]=serde_json::json!(8);
        assert!(native_dimensions(&stale).is_err());
        let mut hidden=report.clone();
        hidden["requirement_links"][0]["native_group_members"][1]["visible_views"]=serde_json::json!([]);
        assert!(native_dimensions(&hidden).is_err());
    }
    #[test]
    fn depth_pmi_rejects_other_stage_or_swapped_endpoint(){
        let report=serde_json::json!({
            "required":[{"id":"counterbore/depth","nominal":5.}],
            "requirement_links":[{"requirement_id":"counterbore/depth","links":{"role":"counterbore.depth"},
                "native_stage_binding":{"face_topology_ids":[30,31],"record_id":"holes/0"},
                "native_depth_end_binding":{"from":{"face_topology_ids":[11]},"to":{"face_topology_ids":[12]}}}],
            "native_pmi_placed_count":1,"native_pmi_placement":[
                {"requirement_id":"counterbore/depth","status":"native_depth_placed","view":ProjectionView::Front.label(),
                "nominal":5.,"text":"5","role":"counterbore.depth","face_topology_ids":[11,12],
                "stage_face_topology_ids":[31,30],"record_id":"holes/0","polylines_mm":[[[0.,0.],[5.,0.]]]}
            ]});
        assert!(native_dimensions(&report).is_ok());
        let mut stale=report.clone();
        stale["native_pmi_placement"][0]["stage_face_topology_ids"]=serde_json::json!([40]);
        assert!(native_dimensions(&stale).is_err());
        let mut missing=report.clone();missing["native_pmi_placement"][0]["record_id"]=serde_json::Value::Null;
        assert!(native_dimensions(&missing).is_err());
        let mut swapped=report;
        swapped["native_pmi_placement"][0]["face_topology_ids"]=serde_json::json!([12,11]);
        assert!(native_dimensions(&swapped).is_err());
    }
    #[test]
    fn turned_step_diameter_preserves_original_multiface_stage(){
        let report=serde_json::json!({
            "required":[{"id":"turned/1","nominal":16.}],
            "requirement_links":[{"requirement_id":"turned/1","links":{"role":"diameter"},
                "native_stage_binding":{"face_topology_ids":[70,71]}}],
            "native_pmi_placed_count":1,"native_pmi_placement":[
                {"requirement_id":"turned/1","status":"native_diameter_placed","view":ProjectionView::Front.label(),
                "nominal":16.,"text":"⌀16","role":"diameter","placement_family":"turned",
                "face_topology_ids":[70,71],"site_face_topology_id":71,"polylines_mm":[[[0.,0.],[1.,1.]]]}
            ]});
        let native=native_dimensions(&report).unwrap();
        assert_eq!(native[0].face_ids,vec![70,71]);
        let mut stale=report;
        stale["native_pmi_placement"][0]["role"]=serde_json::json!("bore.diameter");
        assert!(native_dimensions(&stale).is_err());
    }
    #[test]
    fn section_depth_requires_both_cut_ends_and_a_cut_stage(){
        let report=serde_json::json!({
            "required":[{"id":"depth","nominal":5.}],
            "section_context":{"view":ProjectionView::Front.label(),"cut_face_topology_ids":[11,12,31]},
            "requirement_links":[{"requirement_id":"depth","links":{"role":"bore.depth"},
                "native_stage_binding":{"face_topology_ids":[30,31],"record_id":"holes/0"},
                "native_depth_end_binding":{"from":{"face_topology_ids":[11]},"to":{"face_topology_ids":[12]}}}],
            "native_pmi_placed_count":1,"native_pmi_placement":[
                {"requirement_id":"depth","status":"native_depth_placed","view":ProjectionView::Front.label(),
                "section_bound":true,"nominal":5.,"text":"5","role":"bore.depth","face_topology_ids":[11,12],
                "stage_face_topology_ids":[31,30],"record_id":"holes/0","polylines_mm":[[[0.,0.],[5.,0.]]]}
            ]});
        let native=native_dimensions(&report).unwrap();
        assert!(native[0].section_only);
        let mut wrong=report.clone();
        wrong["section_context"]["cut_face_topology_ids"]=serde_json::json!([11,12]);
        assert!(native_dimensions(&wrong).is_err());
        wrong=report.clone();
        wrong["section_context"]["cut_face_topology_ids"]=serde_json::json!([11,31]);
        assert!(native_dimensions(&wrong).is_err());
        wrong=report;
        wrong["section_context"]=serde_json::Value::Null;
        assert!(native_dimensions(&wrong).is_err());
    }
    #[test]
    fn production_annotation_validation(){
        let v=view(ProjectionView::Front);
        let mut a=DrawingAnnotationCandidate{
            feature_index:None,feature_family:"test".into(),view:ProjectionView::Front,
            kind:DrawingAnnotationKind::OverallDimension,text:"20".into(),
            anchor:[10.,12.],geometry:vec![[0.,12.],[20.,12.]],
            source:ProjectionSource::Edge(TopologyId(7)),related_sources:vec![],
        };
        let options=SheetOptions{annotations:true,centerlines:true,..Default::default()};
        let render=|a:&DrawingAnnotationCandidate|{
            let inputs=[SheetInput{view:ProjectionView::Front,drawing:&v,
                annotations:std::slice::from_ref(a),backend:"Haecceity",section:None}];
            export_svg(&inputs,&options,"test",Some("test"))
        };
        let svg=render(&a).unwrap();
        assert!(svg.contains("data-source=\"edge:7\""));
        assert!(svg.contains(">20</text>"));
        a.source=ProjectionSource::Face(TopologyId(7));
        assert!(render(&a).is_err());
        a.related_sources.push(ProjectionSource::Edge(TopologyId(7)));
        assert!(render(&a).is_ok());
        a.geometry.pop();
        assert!(render(&a).is_err());
        a.geometry.clear();
        assert!(render(&a).is_err());
        a.geometry=vec![[0.,12.],[20.,12.]];
        a.text.clear();
        assert!(render(&a).is_err());
        a.kind=DrawingAnnotationKind::HoleCenterline;
        assert!(render(&a).is_ok());
        a.anchor=[f64::NAN,0.];
        assert!(render(&a).is_err());
        a.anchor=[10.,12.];
        a.view=ProjectionView::Top;
        assert!(render(&a).is_err());
    }
    #[test]
    fn reference_backend_requires_explicit_opt_in(){
        let v=view(ProjectionView::Front);
        let input=[SheetInput{view:ProjectionView::Front,drawing:&v,annotations:&[],backend:"OCCT fallback",section:None}];
        let mut options=SheetOptions::default();
        assert!(export_svg(&input,&options,"",Some("A-A")).is_err());
        options.allow_reference_backend=true;
        assert!(export_svg(&input,&options,"",Some("A-A")).unwrap().contains("OCCT fallback"));
    }
    #[test]
    fn exact_line_and_full_ellipse_use_native_svg_geometry(){
        let line=Exact::Line([1.,2.],[4.,6.]);
        let (path,kind,meta)=svg_curve_path(&[],Some(&line),1.,|p|[p[0],-p[1]]).unwrap();
        assert_eq!(kind,"exact-line");assert!(path.contains("L 4.000000000 -6.000000000"));assert!(meta.is_some());
        let ellipse=Exact::Conic{centre:[0.,0.],radii:[5.,2.],x_axis:[1.,0.],y_axis:[0.,1.],t0:0.,t1:std::f64::consts::TAU};
        let (path,kind,_)=svg_curve_path(&[],Some(&ellipse),2.,|p|[2.*p[0],-2.*p[1]]).unwrap();
        assert_eq!(kind,"exact-conic");
        assert_eq!(path.matches(" A ").count(),2);
        assert!(path.contains("A 10.000000000 4.000000000"));
        let mut b=Bounds::empty();include_exact_bounds(&mut b,ProjectionView::Front,&ellipse).unwrap();
        assert!((b.span(0)-10.).abs()<1e-9 && (b.span(1)-4.).abs()<1e-9);
    }
    #[test]
    fn rational_spline_data_is_preserved_without_claiming_svg_exactness(){
        let nurbs=Exact::Nurbs{degree:1,poles:vec![[0.,0.],[2.,3.]],weights:vec![1.,2.],knots:vec![0.,0.,1.,1.],t0:0.,t1:1.};
        let (_,kind,meta)=svg_curve_path(&[[0.,0.],[2.,3.]],Some(&nurbs),1.,|p|p).unwrap();
        assert_eq!(kind,"sampled-nurbs-with-exact-data");
        assert_eq!(meta.unwrap()["weights"],serde_json::json!([1.,2.]));
    }

    #[test]
    fn section_svg_uses_evenodd_and_does_not_fill_open_contours(){
        let drawing=view(ProjectionView::Front);
        let cut=crate::drawing_engine::prepare_section_contours(vec![
            vec![[0.,0.],[20.,0.],[20.,20.],[0.,20.],[0.,0.]],
            vec![[5.,5.],[5.,15.],[15.,15.],[15.,5.],[5.,5.]],
        ],1e-5).unwrap();
        let options=SheetOptions::default();
        let input=[SheetInput{view:ProjectionView::Front,drawing:&drawing,annotations:&[],backend:"Haecceity",section:Some(&cut)}];
        let svg=export_svg(&input,&options,"section",Some("A-A")).unwrap();
        assert!(svg.contains("fill-rule=\"evenodd\""));
        assert!(svg.contains("data-hatch-status=\"closed-evenodd\""));
        assert_eq!(svg.matches("data-section-outline=\"Haecceity\"").count(),2);
        let open=crate::drawing_engine::prepare_section_contours(vec![vec![[0.,0.],[10.,0.]]],1e-5).unwrap();
        let input=[SheetInput{view:ProjectionView::Front,drawing:&drawing,annotations:&[],backend:"Haecceity",section:Some(&open)}];
        let svg=export_svg(&input,&options,"section",Some("A-A")).unwrap();
        assert!(svg.contains("data-hatch-status=\"refused-open-or-ambiguous\""));
        assert!(!svg.contains("fill-rule=\"evenodd\""));
    }

    #[test]
    fn annotation_style_formats_dimension_text_and_reference_style(){
        let mut style=AnnotationStyle::default();
        assert_eq!(style.format_text("61.500000000000014",false),"61.5");
        assert_eq!(style.format_text("1955",false),"1955");
        assert_eq!(style.format_text("2× ⌀3.6",false),"2× ⌀3.6");
        assert_eq!(style.format_text("THIN WALL THICKNESS 0.9999999999993262 REF",true),"THIN WALL THICKNESS 1 REF");
        style.dimension_decimals=3;
        style.dimension_trim_zeros=false;
        assert_eq!(style.format_text("5.199999999999726",false),"5.200");
        style.dimension_trim_zeros=true;
        style.reference_parens=true;
        assert_eq!(style.format_text("FILLET R0.20000000001 REF",true),"(FILLET R0.2)");
        assert_eq!(style.format_text("FILLET R0.2 REF",false),"FILLET R0.2 REF");
        style.dimension_decimals=9;
        assert_eq!(style.sanitized().dimension_decimals,4);
    }

    #[test]
    fn native_dimension_split_separates_shrunken_glyphs_from_geometry(){
        // Witness lines + arrowheads + a tiny text cluster (as produced by the kernel layout).
        let polylines=vec![
            vec![[0.,0.],[0.,12.]],
            vec![[20.,0.],[20.,12.]],
            vec![[0.,6.],[8.5,6.]],
            vec![[10.2,6.],[20.,6.]],
            vec![[0.6,5.9],[0.1,6.1]],
            vec![[19.9,6.1],[19.4,5.9]],
            vec![[9.2,5.9],[9.2,6.05]],
            vec![[9.3,5.9],[9.35,6.05]],
            vec![[9.4,5.9],[9.45,6.05]],
        ];
        let split=split_native_dimension(&polylines);
        assert_eq!(split.geometry.len(),6);
        let (center,vertical)=split.text_anchor.unwrap();
        assert!((center[0]-9.3).abs()<0.2 && (center[1]-5.975).abs()<0.1);
        assert!(!vertical);
        // Vertical text cluster: tall bounding box.
        let vertical=vec![
            vec![[0.,0.],[0.,30.]],
            vec![[0.5,10.],[1.2,10.]],
            vec![[0.5,10.5],[1.2,10.5]],
            vec![[0.5,11.],[1.2,11.]],
        ];
        let split=split_native_dimension(&vertical);
        assert_eq!(split.geometry.len(),1);
        let (_,is_vertical)=split.text_anchor.unwrap();
        assert!(is_vertical);
        // A lone long line has no glyph cluster: geometry is kept verbatim.
        let split=split_native_dimension(&[vec![[0.,0.],[10.,0.]]]);
        assert!(split.text_anchor.is_none());
        assert_eq!(split.geometry.len(),1);
    }

    #[test]
    fn annotation_style_extras_render_bom_balloons_notes_and_roughness(){
        let drawing=view(ProjectionView::Front);
        let mut options=SheetOptions{paper:Paper::A4,scale:SheetScale::One,..Default::default()};
        options.style.bom_enabled=true;
        options.style.bom_corner=BomCorner::BottomRight;
        options.style.bom_rows="法兰,1,45 钢,锻件\n2,螺栓,4,Q235,".into();
        options.style.balloon_enabled=true;
        options.style.general_tolerance="GB/T 1804-m".into();
        options.style.fit_note="GB/T 1800.2".into();
        options.style.roughness_enabled=true;
        options.style.roughness_ra=3.2;
        let input=[ViewSheetInput{kind:ProjectionView::Front,label:"主视图".into(),drawing:&drawing,backend:"Haecceity"}];
        let page=preview_views_sheet(&input,&options,"测试构件").unwrap();
        assert!(page.svg.contains("data-annotation-style=\"bom\""));
        assert!(page.svg.contains("data-bom-corner=\"右下\""));
        assert!(page.svg.contains("data-annotation-style=\"balloon\""));
        assert!(page.svg.contains("data-annotation-style=\"notes\""));
        assert!(page.svg.contains("data-annotation-style=\"roughness\""));
        assert!(page.svg.contains("法兰") && page.svg.contains("螺栓"));
        assert!(page.svg.contains("一般公差：GB/T 1804-m"));
        assert!(page.svg.contains("配合：GB/T 1800.2"));
        assert!(page.svg.contains("Ra 3.2"));
        assert!(page.labels.iter().any(|label| label.text=="法兰"));
        assert!(page.labels.iter().any(|label| label.text=="1" && label.centred));
        assert!(page.stroke_count()>4, "BOM grid and balloon ring must be vector lines on the page");
        // Default style keeps every existing sheet byte-for-byte free of extras.
        let plain=SheetOptions{paper:Paper::A4,scale:SheetScale::One,..Default::default()};
        let plain_page=preview_views_sheet(&input,&plain,"测试构件").unwrap();
        assert!(!plain_page.svg.contains("data-annotation-style"));
        assert_eq!(plain_page.stroke_count(),page.stroke_count().min(plain_page.stroke_count()));
        assert!(page.stroke_count()>plain_page.stroke_count());
    }

}
