use aag_rs::{GraphInput, Statistics};
fn graph() -> GraphInput {
    GraphInput { face_ids: vec![42, 99], face_attr: vec![[0.;10];2],
        edge_src: vec![0,1],edge_dst: vec![1,0],edge_attr: vec![[0.;12];2], face_grid: vec![vec![0.;175];2] }
}
#[test] fn raw_contract_and_zero_std() {
    let g = graph(); g.validate().unwrap();
    let (fa,ea)=Statistics::upstream().unwrap().standardize(&g).unwrap();
    assert_eq!(fa.len(),20); assert_eq!(ea.len(),24);
    assert_eq!(fa[3],0.); assert!(fa.iter().chain(&ea).all(|v|v.is_finite()));
}
#[test] fn rejects_wrong_identity_or_edge_or_grid() {
    let mut g=graph(); g.face_ids[1]=42; assert!(g.validate().is_err());
    let mut g=graph(); g.edge_dst[0]=2; assert!(g.validate().is_err());
    let mut g=graph(); g.face_grid[0].pop(); assert!(g.validate().is_err());
    let mut g=graph(); g.edge_attr[0][0]=f32::NAN; assert!(g.validate().is_err());
}
#[test] fn upstream_json_preserves_rows() {
    let value=serde_json::json!({
        "graph":{"num_nodes":2,"edges":[[1,0],[0,1]]},
        "graph_face_attr":vec![vec![0.;10];2],
        "graph_edge_attr":vec![vec![0.;12];2],
        "graph_face_grid":vec![vec![vec![vec![0.;5];5];7];2]
    });
    let g=GraphInput::from_upstream_json(&value.to_string(),vec![99,42]).unwrap();
    assert_eq!(g.edge_src,vec![1,0]); assert_eq!(g.face_ids,vec![99,42]);
}
