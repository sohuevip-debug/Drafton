//! Paper-space presentation, independent of the native 3D camera.
//! Page/View separation inspired by FreeCAD TechDraw DrawPage, not copied
//! C++/Qt code. No recognition, HLR, or CAD geometry algorithms here.
use egui::{Color32,Pos2,Vec2,Stroke,Sense};
use crate::machining::legacy_quiddity::ProjectionSource;

#[derive(Default)]
pub(crate) struct Page {
    pub(crate) size_mm:[f64;2],
    pub(crate) scale_label:String,
    pub(crate) labels:Vec<([f64;2],String,bool)>,
    pub(crate) svg:String,
    lines:Vec<PaperLine>,
    hatch_lines:Vec<PaperLine>,
}
struct PaperLine{
    points:Vec<[f64;2]>,
    width:f64,
    dash:Option<[f64;2]>,
    source:Option<ProjectionSource>,
}
impl Page{
    pub(crate) fn line(&mut self,points:Vec<[f64;2]>,width:f64,dash:Option<[f64;2]>,source:Option<ProjectionSource>){
        if points.len()<2||points.iter().flatten().any(|v|!v.is_finite())||!width.is_finite()||width<=0.{return;}
        if let Some([d,g])=dash{if !d.is_finite()||!g.is_finite()||d<=0.||g<=0.{return;}}
        self.lines.push(PaperLine{points,width,dash,source});
    }
    /// Clip paper-space hatch strokes to the already certified section loops.
    /// Even-odd parity, including holes, matches the SVG fill rule.
    /// This is display styling, not section topology reconstruction.
    pub(crate) fn hatch(&mut self,rings:&[Vec<[f64;2]>],spacing:f64,angle:f64,width:f64)->Result<(),String>{
        if !spacing.is_finite()||spacing<=0.||!angle.is_finite()||!width.is_finite()||width<=0.{return Err("剖面线参数无效".into());}
        let t=angle.to_radians();
        let normal=[t.cos(),t.sin()];
        let axis=[-t.sin(),t.cos()];
        let dot=|p:[f64;2],v:[f64;2]|p[0]*v[0]+p[1]*v[1];
        let mut lo=f64::INFINITY;let mut hi=f64::NEG_INFINITY;
        for ring in rings{
            if ring.len()<3||ring.iter().flatten().any(|v|!v.is_finite()){return Err("剖面线轮廓无效".into());}
            for &p in ring{let u=dot(p,normal);lo=lo.min(u);hi=hi.max(u);}
        }
        if rings.is_empty(){return Ok(());}
        let start=(lo/spacing).ceil();let end=(hi/spacing).floor();
        if !start.is_finite()||!end.is_finite()||end-start>10000.{return Err("剖面线数量超限".into());}
        let mut lines=Vec::new();
        for k in (start as i64)..=(end as i64){
            let u=k as f64*spacing;
            let mut hits=Vec::new();
            for ring in rings{
                for i in 0..ring.len(){
                    let a=ring[i];let b=ring[(i+1)%ring.len()];
                    let x=dot(a,normal);let y=dot(b,normal);
                    if (x<=u&&u<y)||(y<=u&&u<x){
                        let f=(u-x)/(y-x);
                        hits.push(dot(a,axis)+f*(dot(b,axis)-dot(a,axis)));
                    }
                }
            }
            hits.sort_by(f64::total_cmp);
            if hits.len()%2!=0{return Err("剖面线交点奇偶不一致".into());}
            for pair in hits.chunks_exact(2){
                if pair[1]-pair[0]<=1e-9{continue;}
                let p=|v:f64|[normal[0]*u+axis[0]*v,normal[1]*u+axis[1]*v];
                lines.push(PaperLine{points:vec![p(pair[0]),p(pair[1])],width,dash:None,source:None});
                if lines.len()>200000{return Err("剖面线段数量超限".into());}
            }
        }
        self.hatch_lines.extend(lines);
        Ok(())
    }
    pub(crate) fn rectangle(&mut self,a:[f64;2],b:[f64;2],width:f64){
        self.line(vec![a,[b[0],a[1]],b,[a[0],b[1]],a],width,None,None);
    }
}
/// Reject near-tied distinct source identities rather than guessing from draw order.
fn unique_pick(candidates:&[(ProjectionSource,f32)],radius:f32,tie:f32)->Option<ProjectionSource>{
    let &(source,best)=candidates.iter().filter(|(_,d)|d.is_finite()&&*d<radius)
        .min_by(|a,b|a.1.total_cmp(&b.1))?;
    if candidates.iter().any(|(other,d)|*other!=source&&d.is_finite()&&*d<radius&&*d-best<=tie){return None;}
    Some(source)
}
struct Sheet{
    id:u64,
    title:String,
    geometry:Option<cad_ir::GeometryId>,
    page:Page,
    zoom:f32,
    pan:Vec2,
    selection:Option<ProjectionSource>,
    feature_sources:Vec<ProjectionSource>,
}
#[derive(Default)]
pub(crate) struct Workspace{
    next_id:u64,
    sheets:Vec<Sheet>,
    pub(crate) active:Option<u64>,
    export_status:String,
}
impl Workspace{
    pub(crate) fn add(&mut self,title:String,geometry:Option<cad_ir::GeometryId>,page:Page){
        self.next_id+=1;
        let id=self.next_id;
        self.sheets.push(Sheet{id,title,geometry,page,zoom:1.,pan:Vec2::ZERO,selection:None,feature_sources:Vec::new()});
        self.active=Some(id);
    }
    pub(crate) fn tabs(&mut self,ui:&mut egui::Ui){
        if self.sheets.is_empty(){return;}
        egui::ScrollArea::horizontal().id_salt("drawing_sheet_tabs").show(ui,|ui|{
            ui.horizontal(|ui|{
                if ui.selectable_label(self.active.is_none(),"三维模型").clicked(){self.active=None;}
                if ui.button("导出全部 Sheet").clicked(){
                    if let Some(dir)=rfd::FileDialog::new().pick_folder(){
                        let mut exported=0;
                        let mut errors=Vec::new();
                        for sheet in &self.sheets{
                            let path=dir.join(format!("sheet_{:04}.svg",sheet.id));
                            // Never silently overwrite an existing drawing.
                            match std::fs::OpenOptions::new().write(true).create_new(true).open(&path).and_then(|mut file|std::io::Write::write_all(&mut file,sheet.page.svg.as_bytes())){
                                Ok(())=>exported+=1,Err(e)=>errors.push(format!("Sheet {}: {e}",sheet.id)),
                            }
                        }
                        self.export_status=format!("已导出 {exported}/{} 张图纸；{}",self.sheets.len(),errors.join("; "));
                    }
                }
                for sheet in &self.sheets{
                    if ui.selectable_label(self.active==Some(sheet.id),format!("Sheet {} · {}",sheet.id,sheet.title)).clicked(){self.active=Some(sheet.id);}
                }
            });
        });
        if !self.export_status.is_empty(){ui.label(&self.export_status);}
        ui.separator();
    }
    /// Find an existing page only by definition and typed source identity.
    /// Prefer the currently active page, otherwise stable creation order.
    pub(crate) fn locate_source(&mut self,geometry:cad_ir::GeometryId,source:ProjectionSource)->bool{
        let matches=|sheet:&Sheet|sheet.geometry==Some(geometry)&&sheet.page.lines.iter().any(|line|line.source==Some(source));
        let index=self.sheets.iter().position(|s|Some(s.id)==self.active&&matches(s))
            .or_else(||self.sheets.iter().position(matches));
        let Some(index)=index else{return false};
        let sheet=&mut self.sheets[index];
        sheet.selection=Some(source);
        sheet.feature_sources.clear();
        self.active=Some(sheet.id);
        true
    }
    /// Highlight only directly attributable projection sources from an existing feature.
    /// Prefer the page with the greatest number of distinct matching sources.
    pub(crate) fn locate_feature_sources(&mut self,geometry:cad_ir::GeometryId,sources:&[ProjectionSource])->usize{
        let mut best=None;
        let mut best_count=0;
        for (index,sheet) in self.sheets.iter().enumerate(){
            if sheet.geometry!=Some(geometry){continue;}
            let mut matched=Vec::new();
            for line in &sheet.page.lines{
                if let Some(source)=line.source{
                    if sources.contains(&source)&&!matched.contains(&source){matched.push(source);}
                }
            }
            let count=matched.len();
            if count>best_count||(count>0&&count==best_count&&self.active==Some(sheet.id)){
                best=Some((index,matched));
                best_count=count;
            }
        }
        let Some((index,matched))=best else{return 0};
        let sheet=&mut self.sheets[index];
        sheet.selection=None;
        sheet.feature_sources=matched;
        self.active=Some(sheet.id);
        best_count
    }
    pub(crate) fn selected_source(&self)->Option<(cad_ir::GeometryId,ProjectionSource)>{
        let sheet=self.sheets.iter().find(|s|Some(s.id)==self.active)?;
        Some((sheet.geometry?,sheet.selection?))
    }
    pub(crate) fn draw(&mut self,ui:&mut egui::Ui){
        let Some(id)=self.active else{return};
        let Some(sheet)=self.sheets.iter_mut().find(|s|s.id==id)else{self.active=None;return};
        let mut remove=false;
        ui.horizontal(|ui|{
            ui.label(format!("Sheet {} | {} | {}",sheet.id,sheet.page.scale_label,sheet.geometry.map_or_else(||"无几何 ID".into(),|g|format!("Geometry {}",g.0))));
            if ui.button("适应图纸").clicked(){sheet.zoom=1.;sheet.pan=Vec2::ZERO;}
            if ui.button("导出当前 Sheet").clicked(){
                if let Some(path)=rfd::FileDialog::new().add_filter("SVG",&["svg"]).set_file_name(&format!("sheet_{}.svg",sheet.id)).save_file(){
                    self.export_status=match std::fs::write(path,&sheet.page.svg){Ok(())=>format!("Sheet {} 已导出",sheet.id),Err(e)=>format!("导出失败：{e}")};
                }
            }
            remove=ui.button("删除 Sheet").clicked();
        });
        ui.horizontal(|ui|{ui.label("名称");ui.text_edit_singleline(&mut sheet.title);ui.label(format!("选中：{:?}；特征投影 {} 项",sheet.selection,sheet.feature_sources.len()));});
        if remove{self.sheets.retain(|s|s.id!=id);self.active=self.sheets.last().map(|s|s.id);return;}
        let (rect,response)=ui.allocate_exact_size(ui.available_size().max(Vec2::splat(1.)),Sense::click_and_drag());
        let painter=ui.painter_at(rect);
        painter.rect_filled(rect,0.,Color32::from_gray(105));
        let size=Vec2::new(sheet.page.size_mm[0] as f32,sheet.page.size_mm[1] as f32);
        if !size.x.is_finite()||!size.y.is_finite()||size.x<=0.||size.y<=0.{return;}
        let fit=(rect.width()/size.x).min(rect.height()/size.y)*0.94;
        if !fit.is_finite()||fit<=0.{return;}
        if response.double_clicked(){sheet.zoom=1.;sheet.pan=Vec2::ZERO;}
        if response.hovered(){
            let scroll=ui.input(|i|i.smooth_scroll_delta.y);
            if scroll!=0.{
                let old=sheet.zoom;
                sheet.zoom=(old*(scroll*0.002).exp()).clamp(0.1,100.);
                if let Some(mouse)=response.hover_pos(){let offset=mouse-rect.center()-sheet.pan;sheet.pan+=offset*(1.-sheet.zoom/old);}
            }
        }
        if response.dragged(){sheet.pan+=ui.input(|i|i.pointer.delta());}
        let scale=fit*sheet.zoom;
        let origin=rect.center()+sheet.pan-size*scale*0.5;
        let map=|p:[f64;2]|origin+Vec2::new(p[0] as f32,p[1] as f32)*scale;
        let paper=egui::Rect::from_min_size(origin,size*scale);
        painter.rect_filled(paper,0.,Color32::WHITE);
        let painter=painter.with_clip_rect(rect.intersect(paper));
        if response.clicked()&&!response.double_clicked(){
            sheet.selection=None;
            sheet.feature_sources.clear();
            if let Some(mouse)=response.interact_pointer_pos().filter(|p|paper.contains(*p)){
                let mut candidates=Vec::new();
                for line in &sheet.page.lines{
                    let Some(source)=line.source else{continue};
                    for pair in line.points.windows(2){
                        let a=map(pair[0]);let b=map(pair[1]);let ab=b-a;
                        let t=if ab.length_sq()>0.{((mouse-a).dot(ab)/ab.length_sq()).clamp(0.,1.)}else{0.};
                        let d=mouse.distance(a+ab*t);
                        if d<6.0{candidates.push((source,d));}
                    }
                }
                sheet.selection=unique_pick(&candidates,6.0,0.5);
            }
        }
        for line in sheet.page.hatch_lines.iter().chain(&sheet.page.lines){
            let selected=line.source.is_some_and(|source|sheet.selection==Some(source)||sheet.feature_sources.contains(&source));
            let stroke=Stroke::new((line.width as f32*scale).max(0.6),if selected{Color32::from_rgb(0,110,220)}else{Color32::BLACK});
            let points:Vec<Pos2>=line.points.iter().copied().map(&map).collect();
            if let Some([dash,gap])=line.dash{
                // egui provides the existing dashed polyline renderer.
                painter.extend(egui::Shape::dashed_line(&points,stroke,(dash as f32*scale).max(0.5),(gap as f32*scale).max(0.5)));
            }else{painter.add(egui::Shape::line(points,stroke));}
        }
        for (position,label,centred) in &sheet.page.labels{
            painter.text(map(*position),if *centred{egui::Align2::CENTER_CENTER}else{egui::Align2::LEFT_CENTER},label,egui::FontId::proportional((3.5*scale).max(1.)),Color32::BLACK);
        }
    }
}

#[cfg(test)]
mod tests{
    use super::*;
    #[test]
    fn hatch_preserves_holes_and_disjoint_sections(){
        let ring=|a:f64,b:f64,c:f64,d:f64|vec![[a,b],[c,b],[c,d],[a,d]];
        let mut page=Page::default();
        page.hatch(&[ring(0.,0.,10.,10.),ring(3.,3.,7.,7.),ring(0.,12.,10.,14.)],2.,0.,0.2).unwrap();
        let spans:Vec<_>=page.hatch_lines.iter().filter(|l|l.points[0][0]==4.).map(|l|[l.points[0][1],l.points[1][1]]).collect();
        assert_eq!(spans,vec![[0.,3.],[7.,10.],[12.,14.]]);
        assert!(page.hatch(&[ring(0.,0.,10.,10.)],0.,0.,0.2).is_err());
    }
    #[test]
    fn locate_source_respects_geometry_and_entity_kind(){
        let mut workspace=Workspace::default();
        let id=cad_ir::topology::TopologyId(7);
        let face=ProjectionSource::Face(id);
        let edge=ProjectionSource::Edge(id);
        for (geometry,source) in [(1,face),(2,edge),(2,face)]{
            let mut page=Page::default();
            page.line(vec![[0.,0.],[1.,1.]],0.5,None,Some(source));
            workspace.add("test".into(),Some(cad_ir::GeometryId(geometry)),page);
        }
        assert!(workspace.locate_source(cad_ir::GeometryId(2),edge));
        assert_eq!(workspace.active,Some(2));
        assert_eq!(workspace.selected_source(),Some((cad_ir::GeometryId(2),edge)));
        assert!(!workspace.locate_source(cad_ir::GeometryId(1),edge));
        assert_eq!(workspace.active,Some(2));
        assert!(workspace.locate_source(cad_ir::GeometryId(1),face));
        assert_eq!(workspace.active,Some(1));
    }
    #[test]
    fn overlapping_distinct_sources_are_not_guessed(){
        let id=cad_ir::topology::TopologyId(7);
        let face=ProjectionSource::Face(id);
        let edge=ProjectionSource::Edge(id);
        assert_eq!(unique_pick(&[(face,1.),(edge,1.2)],6.,0.5),None);
        assert_eq!(unique_pick(&[(edge,1.2),(face,1.)],6.,0.5),None);
        assert_eq!(unique_pick(&[(face,1.),(face,1.2)],6.,0.5),Some(face));
        assert_eq!(unique_pick(&[(edge,3.),(face,1.)],6.,0.5),Some(face));
        assert_eq!(unique_pick(&[(face,f32::NAN),(edge,7.)],6.,0.5),None);
    }
    #[test]
    fn invalid_paper_lines_are_rejected(){
        let mut page=Page::default();
        page.line(vec![[0.,0.],[f64::NAN,1.]],0.5,None,None);
        page.line(vec![[0.,0.],[1.,1.]],0.,None,None);
        page.line(vec![[0.,0.],[1.,1.]],0.5,Some([0.,1.]),None);
        assert!(page.lines.is_empty());
        page.line(vec![[0.,0.],[1.,1.]],0.5,Some([1.,1.]),None);
        assert_eq!(page.lines.len(),1);
    }
    #[test]
    fn sheets_keep_independent_camera_and_stable_id(){
        let mut workspace=Workspace::default();
        workspace.add("a".into(),None,Page::default());
        workspace.sheets[0].zoom=3.;
        workspace.add("b".into(),None,Page::default());
        assert_eq!(workspace.active,Some(2));
        assert_eq!(workspace.sheets[0].zoom,3.);
        assert_eq!(workspace.sheets[1].zoom,1.);
        workspace.sheets.remove(0);
        workspace.add("c".into(),None,Page::default());
        assert_eq!(workspace.active,Some(3));
    }
}
