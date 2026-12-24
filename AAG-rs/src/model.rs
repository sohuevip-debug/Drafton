//! Fixed checkpoint architecture. CPU F32 inference; dropout is disabled.
//! Port of whjdark/AAGNet (MIT; see LICENSE).
use anyhow::{ensure, Context, Result};
use candle_core::{Device, DType, Tensor};
use std::{collections::HashMap, path::Path};
use serde::{Serialize, Deserialize};
use crate::{GraphInput, Statistics, features::{Feature, FeatureAccumulator}};
use sha1::{Digest,Sha1};
use std::io::Read;
pub const MAX_DENSE_FACES:usize=4096;
pub const MAX_STREAM_FACES:usize=32768;
pub const DEFAULT_ROW_BLOCK:usize=128;
const EDGE_BLOCK:usize=4096;
const UV_BLOCK:usize=256;

pub struct Model { weights: HashMap<String, Tensor> }

#[derive(Debug, Serialize, Deserialize)]
pub struct Predictions {
    pub face_ids: Vec<u64>,
    pub semantic_logits: Vec<Vec<f32>>,
    /// Single solid: N x N, not symmetrized.
    pub instance_logits: Vec<Vec<f32>>,
    pub bottom_logits: Vec<Vec<f32>>,
}

/// Linear-size result for product integration; no N x N logits retained.
#[derive(Debug,Serialize,Deserialize)]
pub struct FeaturePredictions {
    pub schema_version:u32,
    pub face_ids:Vec<u64>,
    pub semantic_logits:Vec<Vec<f32>>,
    pub bottom_logits:Vec<Vec<f32>>,
    pub features:Vec<Feature>,
}
struct Encoded {semantic:Vec<Vec<f32>>,bottom:Vec<Vec<f32>>,q:Tensor,k:Tensor}

impl Model {
    /// Verify exact upstream Git blob before using trusted pretrained weights.
    pub fn load_pretrained(path:impl AsRef<Path>)->Result<Self>{
        let path=path.as_ref();let mut file=std::fs::File::open(path)?;
        let size=file.metadata()?.len();ensure!(size==1_785_920,"unexpected original checkpoint size {size}");
        let mut hash=Sha1::new();hash.update(format!("blob {size}\0").as_bytes());
        let mut buf=[0u8;65536];loop{let n=file.read(&mut buf)?;if n==0{break;}hash.update(&buf[..n]);}
        let actual=format!("{:x}",hash.finalize());ensure!(actual==crate::CHECKPOINT_GIT_BLOB,"checkpoint Git blob mismatch: {actual}");
        Self::load_pth(path)
    }
    /// Only load trusted checkpoints. No Python or pickle execution.
    pub fn load_pth(path: impl AsRef<Path>) -> Result<Self> {
        let pairs = candle_core::pickle::read_all(path)?;
        let mut weights = HashMap::new();
        for (name, t) in pairs {
            ensure!(weights.insert(name.clone(), t).is_none(), "duplicate tensor {name}");
        }
        let model = Self { weights };
        model.validate_checkpoint()?;
        Ok(model)
    }
    pub fn load_safetensors(path: impl AsRef<Path>) -> Result<Self> {
        let model = Self { weights: candle_core::safetensors::load(path, &Device::Cpu)? };
        model.validate_checkpoint()?;
        Ok(model)
    }
    pub fn tensor_count(&self) -> usize { self.weights.len() }

    fn w(&self, name: &str, shape: &[usize]) -> Result<&Tensor> {
        let t = self.weights.get(name).with_context(|| format!("missing tensor {name}"))?;
        ensure!(t.dims() == shape, "shape mismatch {name}: {:?} vs {shape:?}", t.dims());
        ensure!(t.dtype() == DType::F32, "expected F32: {name}");
        Ok(t)
    }
    fn validate_checkpoint(&self) -> Result<()> {
        let lin = |p: &str, i, o, bias| -> Result<()> {
            self.w(&format!("{p}.weight"), &[o,i])?;
            if bias { self.w(&format!("{p}.bias"), &[o])?; }
            Ok(())
        };
        let norm = |p: &str, d, bn| -> Result<()> {
            for key in ["weight","bias"] { self.w(&format!("{p}.{key}"), &[d])?; }
            if bn {
                for key in ["running_mean","running_var"] { self.w(&format!("{p}.{key}"), &[d])?; }
            }
            Ok(())
        };
        let mlp = |p: &str, i, h, o, post| -> Result<()> {
            lin(&format!("{p}.linears.0"), i, h, false)?;
            norm(&format!("{p}.norms.0"), h, false)?;
            lin(&format!("{p}.linears.1"), h, o, true)?;
            if post { norm(&format!("{p}.post_norm"), o, false)?; }
            Ok(())
        };
        lin("node_attr_encoder.0",10,64,true)?;
        norm("node_attr_encoder.1",64,false)?;
        lin("edge_attr_encoder.0",12,64,true)?;
        norm("edge_attr_encoder.1",64,false)?;
        for (idx,i,o) in [(0,7,16),(3,16,32),(6,32,64)] {
            let p = format!("node_grid_encoder.{idx}");
            self.w(&format!("{p}.weight"), &[o,i,3,3])?;
            self.w(&format!("{p}.bias"), &[o])?;
            norm(&format!("node_grid_encoder.{}",idx+1),o,true)?;
        }
        for idx in 0..2 {
            let p = format!("graph_encoder.node_convs.{idx}");
            norm(&format!("{p}.norm1"),128,false)?;
            lin(&format!("{p}.conv.M"),320,128,true)?;
            lin(&format!("{p}.conv.U"),384,128,true)?;
            norm(&format!("{p}.conv.norm_drop.0"),128,true)?;
            norm(&format!("{p}.norm2"),128,false)?;
            mlp(&format!("{p}.mlp"),128,256,128,true)?;
            for k in ["res_scale1","layer_scale1","res_scale2","layer_scale2"] {
                self.w(&format!("{p}.{k}.scale"), &[128])?;
            }
        }
        norm("graph_encoder.post_norm",128,false)?;
        lin("graph_encoder.linear.linear",128,128,true)?;
        norm("graph_encoder.linear.post_norm",128,false)?;
        mlp("seg_head",256,64,25,false)?;
        mlp("bottom_head",256,64,1,false)?;
        mlp("inst_head.Wq",256,64,64,true)?;
        mlp("inst_head.Wk",256,64,64,true)?;
        Ok(())
    }
    fn linear(&self, x: &Tensor, p: &str, i: usize, o: usize, bias: bool) -> Result<Tensor> {
        let w = self.w(&format!("{p}.weight"), &[o,i])?;
        let y = x.matmul(&w.t()?)?;
        Ok(if bias { y.broadcast_add(self.w(&format!("{p}.bias"), &[o])?)? } else { y })
    }
    fn ln(&self, x: &Tensor, p: &str, d: usize) -> Result<Tensor> {
        let mean = x.mean_keepdim(1)?;
        let centered = x.broadcast_sub(&mean)?;
        let var = centered.sqr()?.mean_keepdim(1)?;
        let y = centered.broadcast_div(&var.affine(1.,1e-5)?.sqrt()?)?;
        Ok(y.broadcast_mul(self.w(&format!("{p}.weight"), &[d])?)?.broadcast_add(self.w(&format!("{p}.bias"), &[d])?)?)
    }
    fn bn(&self, x: &Tensor, p: &str, d: usize, spatial: bool) -> Result<Tensor> {
        let v = |name: &str| -> Result<Tensor> {
            let w = self.w(&format!("{p}.{name}"), &[d])?;
            Ok(if spatial { w.reshape((1,d,1,1))? } else { w.reshape((1,d))? })
        };
        let y = x.broadcast_sub(&v("running_mean")?)?.broadcast_div(&v("running_var")?.affine(1.,1e-5)?.sqrt()?)?;
        Ok(y.broadcast_mul(&v("weight")?)?.broadcast_add(&v("bias")?)?)
    }
    fn mlp(&self, x: &Tensor, p: &str, i: usize, h: usize, o: usize, post: bool, mish: bool) -> Result<Tensor> {
        let a = self.ln(&self.linear(x,&format!("{p}.linears.0"),i,h,false)?,&format!("{p}.norms.0"),h)?;
        let a = if mish { mish_cpu(&a)? } else { a.relu()? };
        let y = self.linear(&a,&format!("{p}.linears.1"),h,o,true)?;
        if post { self.ln(&y,&format!("{p}.post_norm"),o) } else { Ok(y) }
    }
    fn uv(&self, input: &Tensor, n: usize) -> Result<Tensor> {
        let mut x = input.clone();
        for (idx,i,o) in [(0,7,16),(3,16,32),(6,32,64)] {
            let p = format!("node_grid_encoder.{idx}");
            x = x.conv2d(self.w(&format!("{p}.weight"), &[o,i,3,3])?,1,1,1,1)?;
            x = x.broadcast_add(&self.w(&format!("{p}.bias"), &[o])?.reshape((1,o,1,1))?)?;
            x = mish_cpu(&self.bn(&x,&format!("node_grid_encoder.{}",idx+1),o,true)?)?;
        }
        Ok(x.reshape((n,64,25))?.mean(2)?)
    }
    fn node_block(&self, h: &Tensor, he: &Tensor, graph: &GraphInput, idx: usize) -> Result<Tensor> {
        let n = graph.face_ids.len();
        let p = format!("graph_encoder.node_convs.{idx}");
        let x = self.ln(h,&format!("{p}.norm1"),128)?;
        let mut sums = vec![0f32; n*128];
        let mut maxs = vec![f32::NEG_INFINITY; n*128];
        let mut degrees = vec![0usize; n];
        // DGL reducer aggregates incoming directed messages, no self loops added.
        if !graph.edge_src.is_empty() {
            let rows = x.to_vec2::<f32>()?;
            let erows = he.to_vec2::<f32>()?;
            for start in (0..erows.len()).step_by(EDGE_BLOCK) {
                let end=(start+EDGE_BLOCK).min(erows.len());
                let mut input=Vec::with_capacity((end-start)*320);
                for e in start..end {
                    input.extend_from_slice(&rows[graph.edge_src[e]]);
                    input.extend_from_slice(&rows[graph.edge_dst[e]]);
                    input.extend_from_slice(&erows[e]);
                }
                let messages=self.linear(&Tensor::from_vec(input,(end-start,320),&Device::Cpu)?,&format!("{p}.conv.M"),320,128,true)?.to_vec2::<f32>()?;
                for (row,&dst) in messages.iter().zip(&graph.edge_dst[start..end]){
                    degrees[dst]+=1;
                    for(c,&v)in row.iter().enumerate(){sums[dst*128+c]+=v;maxs[dst*128+c]=maxs[dst*128+c].max(v);}
                }
            }
        }
        for (i,&degree) in degrees.iter().enumerate() {
            if degree == 0 { maxs[i*128..(i+1)*128].fill(0.0); }
        }
        let sum = Tensor::from_vec(sums,(n,128),&Device::Cpu)?;
        let max = Tensor::from_vec(maxs,(n,128),&Device::Cpu)?;
        let combined = Tensor::cat(&[&x,&sum,&max],1)?;
        let y = self.linear(&combined,&format!("{p}.conv.U"),384,128,true)?.affine(1.0/(n as f64).sqrt(),0.)?;
        let y = self.bn(&y,&format!("{p}.conv.norm_drop.0"),128,false)?;
        let scale = |x: &Tensor, key: &str| -> Result<Tensor> {
            Ok(x.broadcast_mul(self.w(&format!("{p}.{key}.scale"), &[128])?)?)
        };
        let h = scale(h,"res_scale1")?.add(&scale(&y,"layer_scale1")?)?;
        // Upstream passes nn.Mish as positional last_norm, *not* as act:
        // actual block uses ReLU + final LayerNorm. Preserve checkpoint behavior.
        let y = self.mlp(&self.ln(&h,&format!("{p}.norm2"),128)?,&format!("{p}.mlp"),128,256,128,true,false)?;
        Ok(scale(&h,"res_scale2")?.add(&scale(&y,"layer_scale2")?)?)
    }
    fn encode(&self, graph: &GraphInput, stats: &Statistics) -> Result<Encoded> {
        graph.validate()?;
        let n = graph.face_ids.len();
        ensure!(n <= MAX_STREAM_FACES, "face limit: bounded streaming policy");
        let e = graph.edge_src.len();
        let (fa,ea) = stats.standardize(graph)?;
        let fa = Tensor::from_vec(fa,(n,10),&Device::Cpu)?;
        let fa = self.ln(&self.linear(&fa,"node_attr_encoder.0",10,64,true)?,"node_attr_encoder.1",64)?;
        let mut chunks=Vec::new();
        for rows in graph.face_grid.chunks(UV_BLOCK){
            let ga=Tensor::from_vec(rows.iter().flatten().copied().collect::<Vec<_>>(),(rows.len(),7,5,5),&Device::Cpu)?;
            chunks.push(self.uv(&ga,rows.len())?);
        }
        let grid=Tensor::cat(&chunks,0)?;
        let mut h = Tensor::cat(&[&fa,&grid],1)?;
        let he = if e == 0 {
            Tensor::zeros((0,64),DType::F32,&Device::Cpu)?
        } else {
            let ea = Tensor::from_vec(ea,(e,12),&Device::Cpu)?;
            self.ln(&self.linear(&ea,"edge_attr_encoder.0",12,64,true)?,"edge_attr_encoder.1",64)?
        };
        for idx in [0,1,1] { h = self.node_block(&h,&he,graph,idx)?; }
        let local = self.ln(&h,"graph_encoder.post_norm",128)?;
        let global = self.ln(&self.linear(&local.mean_keepdim(0)?,"graph_encoder.linear.linear",128,128,true)?,"graph_encoder.linear.post_norm",128)?.broadcast_as((n,128))?;
        let feature = Tensor::cat(&[&local,&global],1)?;
        let semantic = self.mlp(&feature,"seg_head",256,64,25,false,true)?.to_vec2::<f32>()?;
        let bottom = self.mlp(&feature,"bottom_head",256,64,1,false,true)?.to_vec2::<f32>()?;
        let q = self.mlp(&feature,"inst_head.Wq",256,64,64,true,true)?;
        let k = self.mlp(&feature,"inst_head.Wk",256,64,64,true,true)?;
        ensure!(semantic.iter().flatten().chain(bottom.iter().flatten()).all(|x|x.is_finite()),"nonfinite prediction");
        Ok(Encoded{semantic,bottom,q,k})
    }
    /// Backwards-compatible dense API, with explicit quadratic memory cap.
    pub fn predict(&self,graph:&GraphInput,stats:&Statistics)->Result<Predictions>{
        ensure!(graph.face_ids.len()<=MAX_DENSE_FACES,"dense output limited to 4096 faces; use predict_features or visit_logits");
        let Encoded{semantic,bottom,q,k}=self.encode(graph,stats)?;
        let instance=q.matmul(&k.t()?)?.to_vec2::<f32>()?;
        ensure!(instance.iter().flatten().all(|x|x.is_finite()),"nonfinite instance logits");
        Ok(Predictions{face_ids:graph.face_ids.clone(),semantic_logits:semantic,instance_logits:instance,bottom_logits:bottom})
    }
    /// Exact global encoder, blockwise directed logits. Callback receives each row
    /// once in input order. No graph partitioning or lost cross-block adjacency.
    pub fn visit_logits<F>(&self,graph:&GraphInput,stats:&Statistics,block:usize,mut callback:F)->Result<FeaturePredictions>
    where F:FnMut(usize,&[f32])->Result<()>{
        ensure!((1..=1024).contains(&block),"row block must be 1..1024");
        let Encoded{semantic,bottom,q,k}=self.encode(graph,stats)?;
        let n=graph.face_ids.len();let kt=k.t()?;
        let mut acc=FeatureAccumulator::new(&graph.face_ids,&semantic,&bottom);
        for start in (0..n).step_by(block){
            let count=block.min(n-start);
            let rows=q.narrow(0,start,count)?.matmul(&kt)?.to_vec2::<f32>()?;
            for(offset,row)in rows.iter().enumerate(){acc.push(start+offset,row)?;callback(start+offset,row)?;}
        }
        let features=acc.finish();
        Ok(FeaturePredictions{schema_version:crate::SCHEMA_VERSION,face_ids:graph.face_ids.clone(),semantic_logits:semantic,bottom_logits:bottom,features})
    }
    pub fn predict_features(&self,graph:&GraphInput,stats:&Statistics)->Result<FeaturePredictions>{
        self.visit_logits(graph,stats,DEFAULT_ROW_BLOCK,|_,_|Ok(()))
    }
}
fn mish_cpu(x: &Tensor) -> Result<Tensor> {
    let v = x.flatten_all()?.to_vec1::<f32>()?.into_iter().map(|v| {
        let sp = if v > 20.0 { v } else { v.exp().ln_1p() };
        v * sp.tanh()
    }).collect::<Vec<_>>();
    Ok(Tensor::from_vec(v,x.shape().clone(),&Device::Cpu)?)
}
