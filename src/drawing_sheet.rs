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
    fn dimensions(self, landscape: bool) -> [f64;2] {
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
    fn ratio(self) -> Option<f64> {
        match self {Self::Auto=>None,Self::Ten=>Some(10.),Self::Five=>Some(5.),Self::Two=>Some(2.),Self::One=>Some(1.),Self::Half=>Some(0.5),Self::Fifth=>Some(0.2),Self::Tenth=>Some(0.1),Self::Twentieth=>Some(0.05),Self::Fiftieth=>Some(0.02),Self::Hundredth=>Some(0.01),Self::TwoHundredth=>Some(0.005),Self::FiveHundredth=>Some(0.002),Self::Thousandth=>Some(0.001)}
    }
}

#[derive(Clone, Debug)]
pub(crate) struct SheetOptions {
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
}
impl Default for SheetOptions {
    fn default() -> Self {
        Self {paper:Paper::A3,landscape:true,frame:true,title_block:true,drawing_number:String::new(),author:String::new(),revision:String::new(),material:String::new(),checker:String::new(),
            binding_margin_mm:20.,frame_margin_mm:10.,frame_line_mm:0.5,
            scale:SheetScale::Auto,first_angle:true,isometric:true,hidden:true,smooth:false,outline_mm:0.5,thin_mm:0.25,
            annotation_text_mm:3.5,annotation_stroke_mm:0.25,hidden_dash_mm:3.,hidden_gap_mm:1.5,annotations:false,feature_reference_notes:false,centerlines:false,hatch:true,hatch_spacing_mm:3.,hatch_angle_deg:45.,allow_reference_backend:false}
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
    if ((t[1]-t[0]).abs()-nominal).abs()>tol{return None;}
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
        ((segment[1][0]-segment[0][0]).hypot(segment[1][1]-segment[0][1])-nominal).abs()>tol{return None;}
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
            Some("native_depth_placed")=>{
                if let Some(mark)=depth_axis_mark(id,view,row,&link["native_stage_binding"],projections,&inventory["section_context"]){marks.push(mark);}
            },
            Some("native_diameter_placed") if row["placement_family"]=="hole"=>{
                if let Some(mark)=centre_mark(id,view,row,&link["native_stage_binding"],projections){
                    if (mark.radius*2.-row["nominal"].as_f64().unwrap_or(f64::NAN)).abs()<=1e-7_f64.max(mark.radius*2e-9){marks.push(mark);}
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
                            (mark.radius*2.-row["nominal"].as_f64().unwrap_or(f64::NAN)).abs()<=1e-7_f64.max(mark.radius*2e-9){marks.push(mark);}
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
    Ok(result)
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
        if !matches!(row["status"].as_str(),Some("native_linear_placed"|"native_diameter_placed"|"native_depth_placed"|"native_group_diameter_placed"|"native_axis_location_placed"|"native_countersink_placed"|"native_pattern_pitch_placed"|"native_bolt_circle_placed"))||row["nominal"]!=req["nominal"]{
            return Err("原版 PMI 状态或名义值不一致".into());
        }
        if !req["nominal"].as_f64().is_some_and(|n|n.is_finite()&&n>0.){return Err("原版 PMI 名义值无效".into());}
        let view=ProjectionView::ORTHOGRAPHIC.into_iter().find(|v|row["view"].as_str()==Some(v.label())).ok_or("原版 PMI 视图不支持")?;
        let text=row["text"].as_str().filter(|t|!t.is_empty()).ok_or("原版 PMI 文字缺失")?;
        let face_ids=serde_json::from_value::<Vec<u64>>(row["face_topology_ids"].clone()).map_err(|e|format!("原版 PMI 面引用无效：{e}"))?;
        let actual=face_ids.iter().copied().collect::<std::collections::BTreeSet<_>>();
        if actual.len()!=face_ids.len()||actual.is_empty(){return Err("原版 PMI 面引用重复或缺失".into());}
        let section_only=!inventory["section_context"].is_null();
        if section_only&&(row["status"]!="native_depth_placed"||row["section_bound"]!=true||inventory["section_context"]["view"].as_str()!=Some(view.label())){
            return Err("剖视图 PMI 与剖切身份不一致".into());
        }
        if !section_only&&row["section_bound"]==true{return Err("剖视标注不能绑定普通视图".into());}
        if row["status"]=="native_linear_placed"{
            if face_ids.len()!=2{return Err("原版 PMI 线性面引用数量不符".into());}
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
        }else if row["status"]=="native_countersink_placed"{
            let link=&inventory["requirement_links"][index];
            let binding=&link["native_cone_binding"];
            let rim=row["rim_edge_topology_id"].as_u64().ok_or("原版沉头孔大端边缺失")?;
            let expected=serde_json::from_value::<Vec<u64>>(binding["binding"]["face_topology_ids"].clone()).map_err(|e|format!("原版沉头孔锥面无效：{e}"))?;
            let point=serde_json::from_value::<[f64;3]>(row["site_mm"].clone()).map_err(|e|format!("原版沉头孔标注位置无效：{e}"))?;
            let (quantity,key)=match row["role"].as_str(){
                Some("countersink.diameter")=>("major_rim_diameter_mm","major_diameter"),
                Some("countersink.angle")=>("included_cone_angle_deg","included_angle"),
                _=>return Err("原版沉头孔标注角色无效".into()),
            };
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
                link["requirement_id"].as_str()!=Some(id)||row["role"]!=(if bolt_circle{"bolt_circle.diameter"}else{"bore.diameter"})||row["role"]!=link["links"]["role"]{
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
        dimensions.push(NativeDimension{view,id:id.into(),text:text.into(),face_ids,section_only,reference_only:false,polylines});
    }
    if inventory["native_pmi_placed_count"].as_u64()!=Some(dimensions.len() as u64){
        return Err("原版 PMI 已布局计数不一致".into());
    }
    Ok(dimensions)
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
        dimensions.push(NativeDimension{view,id:id.into(),text:text.into(),face_ids,section_only:false,reference_only:true,polylines});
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
            let mut matches=inputs.iter().filter(|v|v.view==kind);
            let v=matches.next().ok_or_else(||format!("缺少 {}",kind.label()))?;
            if matches.next().is_some(){return Err(format!("重复 {}",kind.label()));}
            ordered.push((v,col,row));
        }
    }
    let mut bounds=Vec::new();
    let mut label_reserve=0.0_f64;
    for (input,_,_) in &ordered {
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
    }
    if section_label.is_none() {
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
    let grid=if section_label.is_some(){1.}else{2.};
    let cell_w=(width-left-right)/grid;let cell_h=(height-top-bottom)/grid;
    let margin_x=6.+label_reserve*0.5;
    let margin_y=8.+options.annotation_text_mm;
    let fit=bounds.iter().map(|b|((cell_w-2.*margin_x)/b.span(0)).min((cell_h-2.*margin_y)/b.span(1))).fold(f64::INFINITY,f64::min);
    if !fit.is_finite()||fit<=0. {return Err("图纸空间不足，请增大图幅或关闭部分标注".into());}
    let (scale,scale_label)=if let Some(ratio)=options.scale.ratio(){
        if ratio>fit+1e-9{return Err(format!("比例 {} 无法放入当前图纸，请更改比例或图幅",options.scale.label()));}
        (ratio,options.scale.label().to_string())
    }else{
        let preferred=[(10.,"10:1"),(5.,"5:1"),(2.,"2:1"),(1.,"1:1"),(0.5,"1:2"),(0.2,"1:5"),(0.1,"1:10"),(0.05,"1:20"),(0.02,"1:50"),(0.01,"1:100"),(0.005,"1:200"),(0.002,"1:500"),(0.001,"1:1000")];
        let &(ratio,label)=preferred.iter().find(|(ratio,_)|*ratio<=fit+1e-9).ok_or("自动比例超出支持范围 1:1000")?;
        (ratio,label.to_string())
    };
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
            if let Some(page)=preview.as_deref_mut(){page.labels.push(([x+2.,y+3.5+row as f64*7.],line.clone(),false));}
            // Preserve the entire supplied field in the SVG text; use
            // textLength only when conservative glyph width exceeds the cell.
            let estimated=line.chars().map(|c|if c.is_ascii(){2.1}else{3.5}).sum::<f64>();
            let fit=if estimated>w-4.{format!(r#" textLength="{}" lengthAdjust="spacingAndGlyphs""#,w-4.)}else{String::new()};
            let _=write!(svg,r#"<text x="{}" y="{}" font-size="3.5" font-family="sans-serif"{fit}>{}</text>"#,x+2.,y+5.5+row as f64*7.,xml(line));
        }
    }
    for ((input,col,row),b) in ordered.iter().zip(bounds){
        let cx=left+(*col as f64+0.5)*cell_w;let cy=top+(*row as f64+0.5)*cell_h;
        let map=|p:[f64;2]|{let p=mapped(input.view,p);[cx+(p[0]-b.midpoint(0))*scale,cy-(p[1]-b.midpoint(1))*scale]};
        let label=section_label.unwrap_or(input.view.label());
        if let Some(page)=preview.as_deref_mut(){page.labels.push(([cx,top+*row as f64*cell_h+3.],label.to_owned(),true));}
        let _=write!(svg,r#"<g data-view="{}" data-hlr-backend="{}"><text x="{}" y="{}" font-size="3.5" text-anchor="middle">{}</text>"#,xml(label),xml(input.backend),cx,top+*row as f64*cell_h+5.,xml(label));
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
            let faces=mark.face_ids.iter().map(u64::to_string).collect::<Vec<_>>().join(" ");
            let rims=mark.rim_ids.iter().map(u64::to_string).collect::<Vec<_>>().join(" ");
            let kind=if mark.axis_segment.is_some(){"axis"}else if mark.pitch_circle{"pitch_circle"}else{"cross"};
            let _=write!(svg,r#"<g data-native-centerline="{kind}" data-source-id="{}" data-face-ids="{faces}" data-rim-edge-ids="{rims}" fill="none" stroke="black" stroke-width="{}" stroke-dasharray="6 1.5 1 1.5">"#,xml(&mark.id),options.thin_mm);
            if let Some(segment)=mark.axis_segment{
                let [a,b]=segment.map(|p|map(p));
                let length=(b[0]-a[0]).hypot(b[1]-a[1]);
                if !length.is_finite()||length<=0.{return Err("轴中心线图纸长度无效".into());}
                let dx=(b[0]-a[0])*1.5/length;let dy=(b[1]-a[1])*1.5/length;
                if let Some(page)=preview.as_deref_mut(){page.line(vec![[a[0]-dx,a[1]-dy],[b[0]+dx,b[1]+dy]],options.thin_mm,Some([6.,1.5]),None);}
                let _=write!(svg,r#"<path d="M {:.9} {:.9} L {:.9} {:.9}"/>"#,a[0]-dx,a[1]-dy,b[0]+dx,b[1]+dy);
            }else if mark.pitch_circle{
                if let Some(page)=preview.as_deref_mut(){
                    let points=(0..=128).map(|i|{let t=i as f64*std::f64::consts::TAU/128.;[x+radius*t.cos(),y+radius*t.sin()]}).collect();
                    page.line(points,options.thin_mm,Some([6.,1.5]),None);
                }
                let _=write!(svg,r#"<circle cx="{x:.9}" cy="{y:.9}" r="{radius:.9}"/>"#);
            }else{
                let r=radius+1.5;
                if let Some(page)=preview.as_deref_mut(){
                    page.line(vec![[x-r,y],[x+r,y]],options.thin_mm,Some([6.,1.5]),None);
                    page.line(vec![[x,y-r],[x,y+r]],options.thin_mm,Some([6.,1.5]),None);
                }
                let _=write!(svg,r#"<path d="M {:.9} {y:.9} H {:.9} M {x:.9} {:.9} V {:.9}"/>"#,x-r,x+r,y-r,y+r);
            }
            svg.push_str("</g>");
        }
        for dimension in native.iter().filter(|d|d.view==input.view){
            let ids=dimension.face_ids.iter().map(u64::to_string).collect::<Vec<_>>().join(" ");
            let id_kind=if dimension.reference_only{"data-reference-id"}else{"data-requirement-id"};
            let _=write!(svg,r#"<g data-native-pmi="Haecceity" {id_kind}="{}" data-face-ids="{}" aria-label="{}">"#,
                xml(&dimension.id),ids,xml(&dimension.text));
            for points in &dimension.polylines{
                if let Some(page)=preview.as_deref_mut(){page.line(points.iter().copied().map(&map).collect(),options.annotation_stroke_mm,None,None);}
                let (path,_,_)=svg_curve_path(points,None,scale,&map)?;
                let _=write!(svg,r#"<path d="{path}" fill="none" stroke="black" stroke-width="{}"/>"#,options.annotation_stroke_mm);
            }
            svg.push_str("</g>");
        }
        svg.push_str("</g>");
    }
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

}
