use aag_rs::{Predictions,features::{extract,CLASS_NAMES},dataset::{Labels,partition,visit_graphs},metrics::Metrics};
fn p()->Predictions{
    let mut sem=vec![vec![-3.;25];4];sem[0][1]=5.;sem[1][1]=5.;sem[2][23]=5.;sem[3][24]=5.;
    Predictions{face_ids:vec![10,20,30,40],semantic_logits:sem,instance_logits:vec![vec![2.,2.,-1.,-1.],vec![2.,2.,-1.,-1.],vec![-1.,-1.,2.,-1.],vec![-1.,-1.,-1.,2.]],bottom_logits:vec![vec![-1.],vec![1.],vec![-1.],vec![-1.]]}
}
#[test]fn full_class_map_and_instances(){
    assert_eq!(CLASS_NAMES[0],"chamfer");assert_eq!(CLASS_NAMES[23],"round");assert_eq!(CLASS_NAMES[24],"stock");
    let f=extract(&p()).unwrap();assert_eq!(f.len(),2);assert_eq!(f[0].face_ids,vec![10,20]);assert_eq!(f[0].bottom_face_ids,vec![20]);assert_eq!(f[1].class_id,23);
}
#[test]fn original_greedy_directed_assignment(){
    let mut x=p();x.instance_logits[0]=vec![-1.,2.,-1.,-1.];x.instance_logits[1]=vec![2.,2.,-1.,-1.];
    let f=extract(&x).unwrap();assert_eq!(f[0].face_ids,vec![20]);assert!(!f.iter().any(|v|v.face_ids.contains(&10)));
}
#[test]fn labels_and_metrics(){
    let l=serde_json::json!([["test",{"seg":{"0":1,"1":1,"2":23,"3":24},"inst":[[1,1,0,0],[1,1,0,0],[0,0,1,0],[0,0,0,0]],"bottom":{"0":0,"1":1,"2":0,"3":0}}]]);
    let l=Labels::parse(&l.to_string(),"test",&p().face_ids).unwrap();let mut m=Metrics::default();m.add(&p(),&l).unwrap();let v=serde_json::to_value(m.report()).unwrap();
    assert_eq!(v["classes"][1]["localization"]["f1"],1.0);assert_eq!(v["classes"][23]["semantic"]["iou"],1.0);
    assert!(v["classes"][2]["semantic"]["precision"].is_null());
}
#[test]fn streaming_manifest(){
    assert!(partition("a\na\n").is_err());assert!(partition("../a").is_err());let mut seen=vec![];
    visit_graphs(br#"[["a",{"x":1}],["b",{"x":2}]]"#.as_slice(),|name,_|{seen.push(name);Ok(())}).unwrap();assert_eq!(seen,vec!["a","b"]);
}

#[test] fn original_graph_boolean_channels() {
    let mut v=serde_json::json!({"graph":{"num_nodes":2,"edges":[[0,1],[1,0]]},"graph_face_attr":vec![vec![0.;10];2],"graph_edge_attr":vec![vec![0.;12];2],"graph_face_grid":vec![vec![vec![vec![0.;5];5];7];2]});
    v["graph_face_attr"][0][0]=true.into();v["graph_edge_attr"][1][0]=false.into();v["graph_face_grid"][0][6][0][0]=true.into();
    let g=aag_rs::GraphInput::from_upstream_json(&v.to_string(),vec![4,8]).unwrap();
    assert_eq!(g.face_attr[0][0],1.0);assert_eq!(g.edge_attr[1][0],0.0);assert_eq!(g.face_grid[0][150],1.0);
}

#[test]fn missing_diagonal_preserves_original_matrix_and_row_rule(){
    let raw=serde_json::json!([["test",{"seg":{"0":1,"1":1,"2":23,"3":24},"inst":[[0,1,0,0],[1,1,0,0],[0,0,0,0],[0,0,0,0]],"bottom":{"0":0,"1":1,"2":0,"3":0}}]]);
    let l=Labels::parse(&raw.to_string(),"test",&p().face_ids).unwrap();
    assert_eq!(l.instance[0],vec![0,1,0,0]);assert_eq!(l.instance[2],vec![0,0,0,0]);
    assert_eq!(l.features.len(),1);assert_eq!(l.features[0].face_ids,vec![20]);
    assert_eq!(l.audit.missing_diagonal,vec![0,2]);assert_eq!(l.audit.unassigned_nonstock,vec![0,2]);
}
