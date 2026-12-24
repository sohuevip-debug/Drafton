//! Evaluates original MFInstSeg graph archive without loading the whole archive.
use aag_rs::{dataset::{self,Labels},features,metrics::Metrics,Model,Predictions,Statistics};
use anyhow::{ensure,Context,Result};
use serde::{Deserialize,Serialize};
use std::{collections::{HashMap,HashSet},fs::File,io::{BufRead,BufReader},path::Path};

#[derive(Deserialize)]
struct Reference{sample:String,prediction:Predictions,features:Vec<features::Feature>,label_features:Vec<features::Feature>}
#[derive(Default,Serialize)]
struct Parity{models:u64,max_abs:f64,numerical_failures:u64,semantic_mismatches:u64,pair_mismatches:u64,bottom_mismatches:u64,feature_mismatches:u64}
impl Parity{
    fn add(&mut self,p:&Predictions,q:&Predictions)->Result<()>{
        features::validate(q)?;ensure!(p.face_ids==q.face_ids,"reference IDs mismatch");
        for(a,b)in [(&p.semantic_logits,&q.semantic_logits),(&p.instance_logits,&q.instance_logits),(&p.bottom_logits,&q.bottom_logits)]{
            for(x,y)in a.iter().flatten().zip(b.iter().flatten()){
                let d=(*x as f64-*y as f64).abs();self.max_abs=self.max_abs.max(d);
                if d>2e-4+1e-4*(*y as f64).abs(){self.numerical_failures+=1;}
            }
        }
        self.semantic_mismatches+=features::semantic_classes(p)?.iter().zip(features::semantic_classes(q)?).filter(|(a,b)|**a!=*b).count() as u64;
        for(a,b)in p.instance_logits.iter().flatten().zip(q.instance_logits.iter().flatten()){if features::sigmoid_positive(*a)!=features::sigmoid_positive(*b){self.pair_mismatches+=1;}}
        for(a,b)in p.bottom_logits.iter().flatten().zip(q.bottom_logits.iter().flatten()){if features::sigmoid_positive(*a)!=features::sigmoid_positive(*b){self.bottom_mismatches+=1;}}
        if features::extract(p)?!=features::extract(q)?{self.feature_mismatches+=1;}
        self.models+=1;Ok(())
    }
    fn passed(&self)->bool{self.numerical_failures+self.semantic_mismatches+self.pair_mismatches+self.bottom_mismatches+self.feature_mismatches==0}
}
fn main()->Result<()>{
    let a:Vec<_>=std::env::args().collect();
    ensure!(a.len()==6||a.len()==7,"usage: aag-eval <weights.pth> <dataset-root> <partition.txt> <100|1000|all|sample> <report.json> [reference.jsonl]");
    let root=Path::new(&a[2]);let names=dataset::partition(&std::fs::read_to_string(&a[3])?)?;
    let limit=match a[4].as_str(){"100"=>100,"1000"=>1000,"all"=>names.len(),"sample"=>1,_=>anyhow::bail!("invalid tier")};
    ensure!(names.len()>=limit,"partition has fewer than requested samples");
    let ranks:HashMap<_,_>=names.into_iter().take(limit).enumerate().map(|(i,s)|(s,i)).collect();
    let model=Model::load_pretrained(&a[1])?;
    let stats:Statistics=serde_json::from_reader(BufReader::new(File::open(root.join("aag/attr_stat.json"))?))?;
    let mut reference=if a.len()==7{Some(BufReader::new(File::open(&a[6])?).lines())}else{None};
    let mut seen=HashSet::new();let mut failures=Vec::new();let mut label_audits=Vec::new();let mut metrics=Metrics::default();let mut original=Metrics::default();let mut parity=Parity::default();
    let mut tiers=[Metrics::default(),Metrics::default()];let mut ref_tiers=[Metrics::default(),Metrics::default()];
    let mut tier_parity=[Parity::default(),Parity::default()];
    dataset::visit_graphs(BufReader::new(File::open(root.join("aag/graphs.json"))?),|name,value|{
        let Some(&rank)=ranks.get(&name)else{return Ok(())};
        ensure!(seen.insert(name.clone()),"duplicate graph {name}");
        // Reference stream contains every selected record, same archive order.
        let q=if let Some(lines)=&mut reference {
            let line=lines.next().context("reference stream ended early")??;
            let r:Reference=serde_json::from_str(&line)?;ensure!(r.sample==name,"reference sample/order mismatch");Some(r)
        }else{None};
        let result=(||->Result<()>{
            let g=dataset::graph_from_value(value)?;
            let l=Labels::parse(&std::fs::read_to_string(root.join("labels").join(format!("{name}.json")))?,&name,&g.face_ids)?;
            if l.audit.irregular(){label_audits.push(serde_json::json!({"sample":name,"audit":l.audit}));}
            if let Some(r)=&q{
                let mut actual=l.features.clone();let mut expected=r.label_features.clone();
                actual.sort_by(|a,b|a.class_id.cmp(&b.class_id).then(a.face_ids.cmp(&b.face_ids)));
                expected.sort_by(|a,b|a.class_id.cmp(&b.class_id).then(a.face_ids.cmp(&b.face_ids)));
                ensure!(actual==expected,"upstream ground truth parser mismatch");
            }
            let p=model.predict(&g,&stats)?;
            if let Some(r)=&q{let mut actual=features::extract(&r.prediction)?;let mut expected=r.features.clone();actual.sort_by(|a,b|a.class_id.cmp(&b.class_id).then(a.face_ids.cmp(&b.face_ids)));expected.sort_by(|a,b|a.class_id.cmp(&b.class_id).then(a.face_ids.cmp(&b.face_ids)));ensure!(actual==expected,"upstream feature postprocessing mismatch");parity.add(&p,&r.prediction)?; original.add(&r.prediction,&l)?;}
            metrics.add(&p,&l)?;
            for (idx,bound) in [100,1000].into_iter().enumerate(){
                if rank<bound {
                    tiers[idx].add(&p,&l)?;
                    if let Some(r)=&q{tier_parity[idx].add(&p,&r.prediction)?;ref_tiers[idx].add(&r.prediction,&l)?;}
                }
            }
            Ok(())
        })();
        if let Err(e)=result{failures.push(serde_json::json!({"sample":name,"error":format!("{e:#}")}));}
        if seen.len()%100==0{eprintln!("seen={}, evaluated={}, failed={}",seen.len(),metrics.models,failures.len());}
        Ok(())
    })?;
    if let Some(lines)=&mut reference{ensure!(lines.next().is_none(),"extra reference records");}
    let mut missing:Vec<_>=ranks.keys().filter(|k|!seen.contains(*k)).cloned().collect();missing.sort();
    let has_reference=reference.is_some();
    let passed=failures.is_empty()&&missing.is_empty()&&metrics.models as usize==limit&&has_reference&&parity.passed();
    let snapshots:Vec<_>=[100usize,1000].into_iter().enumerate().filter(|(_,n)|*n<=limit).map(|(i,n)|serde_json::json!({"requested":n,"rust":tiers[i].report(),"original":has_reference.then(||ref_tiers[i].report()),"parity":has_reference.then(||&tier_parity[i])})).collect();
    let report=serde_json::json!({"requested":limit,"seen":seen.len(),"evaluated":metrics.models,"missing":missing,"failures":failures,"label_audits":label_audits,"schema_version":aag_rs::SCHEMA_VERSION,"checkpoint_git_blob":aag_rs::CHECKPOINT_GIT_BLOB,
        "tier":a[4],"checkpoint":a[1],"statistics":root.join("aag/attr_stat.json"),"partition":a[3],
        "rust":metrics.report(),"original":has_reference.then(||original.report()),"parity":has_reference.then(||&parity),
        "prefix_tiers":snapshots,"parity_gate_passed":passed});
    std::fs::write(&a[5],serde_json::to_vec_pretty(&report)?)?;
    write_class_csv(Path::new(&a[5]),&report)?;
    eprintln!("requested={limit} evaluated={} reference={} gate={passed}",metrics.models,has_reference);
    ensure!(metrics.models as usize==limit&&report["failures"].as_array().unwrap().is_empty()&&report["missing"].as_array().unwrap().is_empty(),"incomplete corpus; inspect report");
    if has_reference{ensure!(passed,"reference parity failed; inspect report");} else {eprintln!("no independent reference; parity gate not passed");}
    Ok(())
}

fn write_class_csv(path:&Path,report:&serde_json::Value)->Result<()> {
    use std::io::Write;
    let mut out=std::io::BufWriter::new(File::create(path.with_extension("csv"))?);
    writeln!(out,"class_id,class_name,metric,rust_tp,rust_fp,rust_fn,rust_precision,rust_recall,rust_f1,rust_iou,original_tp,original_fp,original_fn,original_precision,original_recall,original_f1,original_iou,delta_f1,delta_iou")?;
    let format=|v:&serde_json::Value|if v.is_null(){String::new()}else{v.to_string()};
    for c in 0..24{
        let rust=&report["rust"]["classes"][c];let original=&report["original"]["classes"][c];
        for kind in ["semantic","recognition","localization"]{
            let a=&rust[kind];let b=&original[kind];
            write!(out,"{c},{},{kind}",features::CLASS_NAMES[c])?;
            for x in [a,b]{for key in ["tp","fp","fn_","precision","recall","f1","iou"]{write!(out,",{}",format(&x[key]))?;}}
            for key in ["f1","iou"]{let delta=a[key].as_f64().zip(b[key].as_f64()).map(|(x,y)|(x-y).to_string()).unwrap_or_default();write!(out,",{delta}")?;}
            writeln!(out)?;
        }
    }
    out.flush()?;Ok(())
}
