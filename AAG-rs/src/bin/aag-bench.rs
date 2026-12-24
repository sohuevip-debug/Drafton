use aag_rs::{GraphInput,Model,Statistics};
use anyhow::{ensure,Result};
use std::time::Instant;
fn main()->Result<()>{
    let a:Vec<_>=std::env::args().collect();ensure!(a.len()==3||a.len()==4,"usage: aag-bench weights.pth faces [dense|stream]");
    let n:usize=a[2].parse()?;let mode=a.get(3).map(String::as_str).unwrap_or("stream");ensure!(mode=="stream"||mode=="dense","invalid mode");ensure!((2..=aag_rs::model::MAX_STREAM_FACES).contains(&n),"supported range exceeded");
    let model=Model::load_pretrained(&a[1])?;
    let mut src=Vec::new();let mut dst=Vec::new();
    // Synthetic bidirectional ring + chord, NOT a CAD accuracy fixture.
    for i in 0..n {for j in [(i+1)%n,(i+n-1)%n,(i+2)%n]{src.push(i);dst.push(j);}}
    let e=src.len();let g=GraphInput{face_ids:(0..n as u64).collect(),face_attr:vec![[0.1;10];n],edge_src:src,edge_dst:dst,edge_attr:vec![[0.2;12];e],face_grid:vec![vec![0.3;175];n]};
    let stats=Statistics::upstream()?;
    let t=Instant::now();
    let predicted=if mode=="dense"{let p=model.predict(&g,&stats)?;ensure!(p.instance_logits.len()==n,"output size");p.face_ids.len()}else{model.predict_features(&g,&stats)?.face_ids.len()};
    let ms=t.elapsed().as_secs_f64()*1000.;ensure!(predicted==n,"output size");
    let peak_kib=std::fs::read_to_string("/proc/self/status").ok().and_then(|x|x.lines().find(|l|l.starts_with("VmHWM:")).and_then(|l|l.split_whitespace().nth(1)).and_then(|v|v.parse::<u64>().ok()));
    println!("{}",serde_json::json!({"synthetic":true,"faces":n,"directed_edges":e,"inference_ms":ms,"process_peak_rss_kib":peak_kib,"mode":mode,"dense_matrix_f32_bytes":n*n*4,"max_instance_block_f32_bytes":if mode=="dense"{n*n*4}else{n*n.min(aag_rs::model::DEFAULT_ROW_BLOCK)*4}}));
    Ok(())
}
