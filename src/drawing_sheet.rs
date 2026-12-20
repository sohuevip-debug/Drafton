//! Drawing-sheet presentation only. All curves, visibility and annotation
//! evidence originate from the existing HLR/Quiddity pipelines.
use std::fmt::Write;
use crate::drawing_engine::{DrawingLineClass, DrawingView};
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
pub(crate) enum SheetScale { Auto, Ten, Five, Two, One, Half, Fifth, Tenth, Twentieth, Fiftieth, Hundredth }
impl SheetScale {
    pub(crate) const ALL: [Self;11] = [Self::Auto,Self::Ten,Self::Five,Self::Two,Self::One,Self::Half,Self::Fifth,Self::Tenth,Self::Twentieth,Self::Fiftieth,Self::Hundredth];
    pub(crate) fn label(self) -> &'static str {
        match self {Self::Auto=>"自动适配",Self::Ten=>"10:1",Self::Five=>"5:1",Self::Two=>"2:1",Self::One=>"1:1",Self::Half=>"1:2",Self::Fifth=>"1:5",Self::Tenth=>"1:10",Self::Twentieth=>"1:20",Self::Fiftieth=>"1:50",Self::Hundredth=>"1:100"}
    }
    fn ratio(self) -> Option<f64> {
        match self {Self::Auto=>None,Self::Ten=>Some(10.),Self::Five=>Some(5.),Self::Two=>Some(2.),Self::One=>Some(1.),Self::Half=>Some(0.5),Self::Fifth=>Some(0.2),Self::Tenth=>Some(0.1),Self::Twentieth=>Some(0.05),Self::Fiftieth=>Some(0.02),Self::Hundredth=>Some(0.01)}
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
    pub(crate) scale: SheetScale,
    pub(crate) first_angle: bool,
    pub(crate) isometric: bool,
    pub(crate) hidden: bool,
    pub(crate) smooth: bool,
    pub(crate) outline_mm: f64,
    pub(crate) thin_mm: f64,
    pub(crate) annotation_text_mm: f64,
    pub(crate) annotations: bool,
    pub(crate) centerlines: bool,
    pub(crate) allow_reference_backend: bool,
}
impl Default for SheetOptions {
    fn default() -> Self {
        Self {paper:Paper::A3,landscape:true,frame:true,title_block:true,drawing_number:String::new(),author:String::new(),
            scale:SheetScale::Auto,first_angle:true,isometric:true,hidden:true,smooth:false,outline_mm:0.5,thin_mm:0.25,
            annotation_text_mm:3.5,annotations:true,centerlines:true,allow_reference_backend:false}
    }
}

pub(crate) struct SheetInput<'a> {
    pub(crate) view: ProjectionView,
    pub(crate) drawing: &'a DrawingView,
    pub(crate) annotations: &'a [DrawingAnnotationCandidate],
    pub(crate) backend: &'a str,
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

fn mapped(view:ProjectionView,p:[f64;2])->[f64;2] {
    // Use the existing camera convention, unchanged from the legacy sheet.
    if view==ProjectionView::Front {[-p[0],p[1]]} else {p}
}
fn visible(class:DrawingLineClass,options:&SheetOptions)->bool {
    (options.hidden || !class.is_hidden()) && (options.smooth || !matches!(class,DrawingLineClass::VisibleSmooth|DrawingLineClass::HiddenSmooth))
}
fn show_annotation(a:&DrawingAnnotationCandidate, o:&SheetOptions)->bool {
    if a.kind==DrawingAnnotationKind::HoleCenterline {o.centerlines} else {o.annotations}
}
fn xml(s:&str)->String {s.replace('&',"&amp;").replace('<',"&lt;").replace('>',"&gt;").replace('"',"&quot;").replace('\'',"&apos;")}
fn source(source:ProjectionSource)->(&'static str,u64) {match source {ProjectionSource::Face(id)=>("face",id.0),ProjectionSource::Edge(id)=>("edge",id.0)}}

pub(crate) fn export_svg(inputs:&[SheetInput<'_>], options:&SheetOptions, title:&str, section_label:Option<&str>)->Result<String,String>{
    let [width,height]=options.paper.dimensions(options.landscape);
    if [options.outline_mm,options.thin_mm,options.annotation_text_mm].iter().any(|n|!n.is_finite()||*n<=0.) ||
        options.thin_mm>options.outline_mm || options.outline_mm>2. || options.annotation_text_mm>10. {
        return Err("线宽或标注字高无效".into());
    }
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
        }
        if !b.valid(){return Err(format!("{} 无可绘制曲线",input.view.label()));}
        for a in input.annotations.iter().filter(|a|show_annotation(a,options)){
            if a.view!=input.view{return Err("标注与投影视图身份不一致".into());}
            if a.geometry.len()%2!=0{return Err("标注线段端点不完整".into());}
            b.include(mapped(input.view,a.anchor))?;
            for &p in &a.geometry{b.include(mapped(input.view,p))?;}
            label_reserve=label_reserve.max(a.text.chars().count() as f64*options.annotation_text_mm*0.7);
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
    let left=if options.frame{20.}else{8.};let right=10.;
    let top=10.;let bottom=if options.title_block{34.}else{10.};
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
    let mut svg=format!(r#"<svg xmlns="http://www.w3.org/2000/svg" width="{width}mm" height="{height}mm" viewBox="0 0 {width} {height}" data-scale="{scale_label}"><rect width="100%" height="100%" fill="white"/>"#);
    if options.frame{
        let _=write!(svg,r#"<rect x="{left}" y="{top}" width="{}" height="{}" fill="none" stroke="black" stroke-width="0.5"/>"#,width-left-right,height-top-10.);
    }
    if options.title_block{
        let x=(width-right-155.).max(left);let y=height-32.;
        let _=write!(svg,r#"<g fill="none" stroke="black" stroke-width="0.35"><rect x="{x}" y="{y}" width="{}" height="22"/><path d="M {x} {} H {} M {x} {} H {}"/></g>"#,width-right-x,y+8.,width-right,y+15.,width-right);
        let projection=if section_label.is_some(){"剖视"}else if options.first_angle{"第一角法"}else{"第三角法"};
        for (row,line) in [format!("{}  |  {}",title,options.drawing_number),format!("{}  比例 {}  单位 mm  {}",projection,scale_label,options.paper.label()),format!("制图：{}  ·  Drafton",options.author)].iter().enumerate(){
            let _=write!(svg,r#"<text x="{}" y="{}" font-size="3.5" font-family="sans-serif">{}</text>"#,x+2.,y+5.5+row as f64*7.,xml(line));
        }
    }
    for ((input,col,row),b) in ordered.iter().zip(bounds){
        let cx=left+(*col as f64+0.5)*cell_w;let cy=top+(*row as f64+0.5)*cell_h;
        let map=|p:[f64;2]|{let p=mapped(input.view,p);[cx+(p[0]-b.midpoint(0))*scale,cy-(p[1]-b.midpoint(1))*scale]};
        let label=section_label.unwrap_or(input.view.label());
        let _=write!(svg,r#"<g data-view="{}" data-hlr-backend="{}"><text x="{}" y="{}" font-size="3.5" text-anchor="middle">{}</text>"#,xml(label),xml(input.backend),cx,top+*row as f64*cell_h+5.,xml(label));
        for c in input.drawing.curves.iter().filter(|c|visible(c.line_class,options)){
            if c.points.len()<2{continue;}
            let mut path=String::new();
            for (i,&p) in c.points.iter().enumerate(){let [x,y]=map(p);let _=write!(path,"{} {x:.6} {y:.6} ",if i==0{"M"}else{"L"});}
            let ids=c.source_topology_ids.iter().map(|id|id.0.to_string()).collect::<Vec<_>>().join(" ");
            let kinds=c.source_entities.iter().map(|s|source(*s).0).collect::<Vec<_>>().join(",");
            let stroke=if matches!(c.line_class,DrawingLineClass::VisibleOutline|DrawingLineClass::VisibleSharp){options.outline_mm}else{options.thin_mm};
            let dash=if c.line_class.is_hidden(){r#" stroke-dasharray="3 1.5""#}else{""};
            let _=write!(svg,r#"<path d="{path}" data-source-topology-ids="{ids}" data-source-kinds="{kinds}" fill="none" stroke="black" stroke-width="{stroke}"{dash}/>"#);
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
            view:kind,line_class:DrawingLineClass::VisibleSharp,points:vec![[0.,0.],[20.,10.]],original_segment_count:1};
        let mut hidden=curve.clone();hidden.line_class=DrawingLineClass::HiddenSharp;
        DrawingView{view:Some(kind),curves:vec![curve,hidden],..Default::default()}
    }
    #[test]
    fn paper_settings_change_actual_svg_and_keep_source_ids(){
        let views=ProjectionView::ALL.map(view);
        let inputs:Vec<_>=views.iter().map(|v|SheetInput{view:v.view.unwrap(),drawing:v,annotations:&[],backend:"Haecceity"}).collect();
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
    fn reference_backend_requires_explicit_opt_in(){
        let v=view(ProjectionView::Front);
        let input=[SheetInput{view:ProjectionView::Front,drawing:&v,annotations:&[],backend:"OCCT fallback"}];
        let mut options=SheetOptions::default();
        assert!(export_svg(&input,&options,"",Some("A-A")).is_err());
        options.allow_reference_backend=true;
        assert!(export_svg(&input,&options,"",Some("A-A")).unwrap().contains("OCCT fallback"));
    }
}
