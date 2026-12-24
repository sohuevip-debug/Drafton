use anyhow::{ensure,Result};
use serde::Serialize;
use crate::{Predictions,dataset::Labels,features::{self,Feature,CLASS_NAMES}};
#[derive(Clone,Default,Debug,Serialize)]
pub struct Counts { pub tp:u64,pub fp:u64,pub fn_:u64 }
impl Counts {
    fn update(&mut self,p:bool,g:bool){match(p,g){(true,true)=>self.tp+=1,(true,false)=>self.fp+=1,(false,true)=>self.fn_+=1,_=>{}}}
    fn detection(&mut self,p:u64,g:u64,t:u64){self.tp+=t;self.fp+=p-t;self.fn_+=g-t;}
    pub fn score(&self)->Scores{
        let div=|a:u64,b:u64|if b==0{None}else{Some(a as f64/b as f64)};
        Scores{tp:self.tp,fp:self.fp,fn_:self.fn_,precision:div(self.tp,self.tp+self.fp),recall:div(self.tp,self.tp+self.fn_),f1:div(2*self.tp,2*self.tp+self.fp+self.fn_),iou:div(self.tp,self.tp+self.fp+self.fn_)}
    }
}
#[derive(Debug,Serialize)]
pub struct Scores{pub tp:u64,pub fp:u64,pub fn_:u64,pub precision:Option<f64>,pub recall:Option<f64>,pub f1:Option<f64>,pub iou:Option<f64>}
#[derive(Default)]
pub struct Metrics {
    semantic:[Counts;25], recognition:[Counts;24], localization:[Counts;24],
    pair:Counts,bottom:Counts,face_iou_sum:[f64;24],face_iou_gt:[u64;24],
    pub models:u64,pub faces:u64,
}
#[derive(Serialize)]
pub struct ClassReport{class_id:usize,name:&'static str,semantic:Scores,recognition:Option<Scores>,localization:Option<Scores>,mean_best_matched_face_iou:Option<f64>}
#[derive(Serialize)]
pub struct Report{pub models:u64,pub faces:u64,classes:Vec<ClassReport>,instance_pair:Scores,bottom:Scores}
fn iou(a:&Feature,b:&Feature)->f64{
    let common=a.face_ids.iter().filter(|x|b.face_ids.binary_search(x).is_ok()).count();
    common as f64/(a.face_ids.len()+b.face_ids.len()-common) as f64
}
impl Metrics{
    pub fn add(&mut self,p:&Predictions,g:&Labels)->Result<()>{
        let sem=features::semantic_classes(p)?; let pred=features::extract(p)?;
        let n=sem.len();ensure!(g.semantic.len()==n && g.bottom.len()==n && g.instance.len()==n && g.instance.iter().all(|r|r.len()==n),"label dimensions");
        for i in 0..n{
            for c in 0..25{self.semantic[c].update(sem[i]==c,g.semantic[i]==c);}
            self.bottom.update(features::sigmoid_positive(p.bottom_logits[i][0]),g.bottom[i]==1);
            for j in 0..n{self.pair.update(features::sigmoid_positive(p.instance_logits[i][j]),g.instance[i][j]==1);}
        }
        for c in 0..24{
            let a:Vec<_>=pred.iter().filter(|f|f.class_id==c).collect();
            let b:Vec<_>=g.features.iter().filter(|f|f.class_id==c).collect();
            self.recognition[c].detection(a.len() as u64,b.len() as u64,a.len().min(b.len()) as u64);
            let mut pairs=Vec::new();
            for(i,x)in a.iter().enumerate(){for(j,y)in b.iter().enumerate(){let v=iou(x,y);if v>0.{pairs.push((v,i,j));}}}
            pairs.sort_by(|x,y|y.0.total_cmp(&x.0).then(x.1.cmp(&y.1)).then(x.2.cmp(&y.2)));
            let mut ua=vec![false;a.len()];let mut ub=vec![false;b.len()];let mut exact=0;
            for(v,i,j)in pairs{if !ua[i]&&!ub[j]{ua[i]=true;ub[j]=true;self.face_iou_sum[c]+=v;if v>=1.-1e-6{exact+=1;}}}
            self.face_iou_gt[c]+=b.len() as u64;
            self.localization[c].detection(a.len() as u64,b.len() as u64,exact);
        }
        self.models+=1;self.faces+=n as u64;Ok(())
    }
    pub fn report(&self)->Report{
        Report{models:self.models,faces:self.faces,classes:(0..25).map(|c|ClassReport{
            class_id:c,name:CLASS_NAMES[c],semantic:self.semantic[c].score(),
            recognition:(c<24).then(||self.recognition[c].score()),localization:(c<24).then(||self.localization[c].score()),
            mean_best_matched_face_iou:if c<24&&self.face_iou_gt[c]>0{Some(self.face_iou_sum[c]/self.face_iou_gt[c] as f64)}else{None}
        }).collect(),instance_pair:self.pair.score(),bottom:self.bottom.score()}
    }
}
