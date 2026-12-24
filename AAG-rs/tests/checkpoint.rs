use aag_rs::{GraphInput, Model, Statistics};
#[test]
#[ignore = "requires pinned upstream checkpoint; CI explicitly runs this test"]
fn original_checkpoint_forward() {
    let path=std::env::var("AAGNET_CHECKPOINT").expect("AAGNET_CHECKPOINT required");
    let m=Model::load_pretrained(path).unwrap();
    assert!(m.tensor_count()>50);
    let g=GraphInput { face_ids:vec![91,4,29],face_attr: vec![[0.1;10];3],
        edge_src:vec![0,1,1,2],edge_dst:vec![1,0,2,1],
        edge_attr:vec![[0.2;12];4],face_grid:vec![vec![0.3;175];3] };
    let p=m.predict(&g,&Statistics::upstream().unwrap()).unwrap();
    assert_eq!(p.face_ids,g.face_ids);
    assert_eq!(p.semantic_logits.len(),3); assert!(p.semantic_logits.iter().all(|x| x.len()==25));
    assert_eq!(p.instance_logits.len(),3); assert!(p.instance_logits.iter().all(|x| x.len()==3));
    assert_eq!(p.bottom_logits.len(),3); assert!(p.bottom_logits.iter().all(|x| x.len()==1));
    assert!(p.semantic_logits[0].iter().any(|x| x.abs()>1e-5));
}

#[test]
#[ignore="requires pinned upstream checkpoint"]
fn streaming_matches_dense_rows_and_features() {
    let path=std::env::var("AAGNET_CHECKPOINT").unwrap();
    let m=Model::load_pretrained(path).unwrap();let stats=Statistics::upstream().unwrap();
    let n=300usize;let mut src=Vec::new();let mut dst=Vec::new();
    for i in 0..n {for j in 1..=16{src.push(i);dst.push((i+j)%n);}}
    let e=src.len();
    let g=GraphInput{face_ids:(10..10+n as u64).collect(),face_attr:vec![[0.1;10];n],edge_src:src,edge_dst:dst,edge_attr:vec![[0.2;12];e],face_grid:vec![vec![0.3;175];n]};
    let dense=m.predict(&g,&stats).unwrap();let mut seen=0;
    let streamed=m.visit_logits(&g,&stats,17,|i,row|{
        assert_eq!(i,seen);seen+=1;
        for (&x,&y) in row.iter().zip(&dense.instance_logits[i]){assert!((x-y).abs()<=2e-4+1e-4*y.abs());assert_eq!(aag_rs::features::sigmoid_positive(x),aag_rs::features::sigmoid_positive(y));}
        Ok(())
    }).unwrap();
    assert_eq!(seen,n);assert_eq!(streamed.features,aag_rs::features::extract(&dense).unwrap());
}
#[test]fn pretrained_rejects_wrong_size(){
    let tmp=std::env::temp_dir().join(format!("aag-invalid-{}.pth",std::process::id()));
    std::fs::write(&tmp,b"bad").unwrap();assert!(Model::load_pretrained(&tmp).is_err());std::fs::remove_file(tmp).unwrap();
}
