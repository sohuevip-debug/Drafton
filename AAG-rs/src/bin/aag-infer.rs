use aag_rs::{GraphInput, Model, Statistics};
use anyhow::{ensure, Context, Result};

fn main() -> Result<()> {
    let args: Vec<_> = std::env::args().collect();
    ensure!(args.len() == 3 || (args.len()==4 && args[3]=="--features"), "usage: aag-infer <checkpoint.pth|checkpoint.safetensors> <graph.json> [--features]");
    let model = if args[1].ends_with(".safetensors") {
        Model::load_safetensors(&args[1])?
    } else { Model::load_pretrained(&args[1])? };
    let graph: GraphInput = serde_json::from_str(&std::fs::read_to_string(&args[2])?).context("graph JSON")?;
    let stats=Statistics::upstream()?;
    if args.len()==4 { println!("{}",serde_json::to_string(&model.predict_features(&graph,&stats)?)?); }
    else { println!("{}",serde_json::to_string(&model.predict(&graph,&stats)?)?); }
    Ok(())
}
