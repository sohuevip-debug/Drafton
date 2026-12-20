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
}
struct PaperLine{
    points:Vec<[f64;2]>,
    width:f64,
    dash:Option<[f64;2]>,
    source:Option<ProjectionSource>,
}
impl Page{
    pub(crate) fn line(&mut self,points:Vec<[f64;2]>,width:f64,dash:Option<[f64;2]>,source:Option<ProjectionSource>){
        if points.len()>=2{self.lines.push(PaperLine{points,width,dash,source});}
    }
    pub(crate) fn rectangle(&mut self,a:[f64;2],b:[f64;2],width:f64){
        self.line(vec![a,[b[0],a[1]],b,[a[0],b[1]],a],width,None,None);
    }
}
struct Sheet{
    id:u64,
    title:String,
    geometry:Option<cad_ir::GeometryId>,
    page:Page,
    zoom:f32,
    pan:Vec2,
    selection:Option<ProjectionSource>,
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
        self.sheets.push(Sheet{id,title,geometry,page,zoom:1.,pan:Vec2::ZERO,selection:None});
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
        ui.horizontal(|ui|{ui.label("名称");ui.text_edit_singleline(&mut sheet.title);ui.label(format!("选中：{:?}",sheet.selection));});
        if remove{self.sheets.retain(|s|s.id!=id);self.active=self.sheets.last().map(|s|s.id);return;}
        let (rect,response)=ui.allocate_exact_size(ui.available_size().max(Vec2::splat(1.)),Sense::click_and_drag());
        let painter=ui.painter_at(rect);
        painter.rect_filled(rect,0.,Color32::from_gray(105));
        let size=Vec2::new(sheet.page.size_mm[0] as f32,sheet.page.size_mm[1] as f32);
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
            if let Some(mouse)=response.interact_pointer_pos().filter(|p|paper.contains(*p)){
                let mut best=6.0_f32;
                for line in &sheet.page.lines{
                    let Some(source)=line.source else{continue};
                    for pair in line.points.windows(2){
                        let a=map(pair[0]);let b=map(pair[1]);let ab=b-a;
                        let t=if ab.length_sq()>0.{((mouse-a).dot(ab)/ab.length_sq()).clamp(0.,1.)}else{0.};
                        let d=mouse.distance(a+ab*t);
                        if d<best{best=d;sheet.selection=Some(source);}
                    }
                }
            }
        }
        for line in &sheet.page.lines{
            let selected=line.source.is_some()&&line.source==sheet.selection;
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
