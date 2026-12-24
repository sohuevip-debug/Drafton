//! Streaming upstream graphs.json reader: one graph in memory at a time.
use anyhow::{ensure, Context, Result};
use serde::{de::{self, SeqAccess, Visitor}, Deserialize, Deserializer};
use serde_json::Value;
use serde::Serialize;
use std::{collections::{BTreeMap,HashSet},fmt,io::Read};
use crate::{GraphInput,features::{Feature,STOCK}};

#[derive(Debug, Deserialize)]
struct RawLabels { seg:BTreeMap<String,usize>, inst:Vec<Vec<u8>>, bottom:BTreeMap<String,u8> }
#[derive(Debug, Clone, Default, Serialize)]
pub struct LabelAudit { pub missing_diagonal:Vec<usize>, pub unassigned_nonstock:Vec<usize>, pub nonclique_rows:Vec<usize>, pub stock_rows_with_links:Vec<usize>, pub mixed_class_proposals:Vec<usize> }
impl LabelAudit { pub fn irregular(&self)->bool { !self.missing_diagonal.is_empty()||!self.unassigned_nonstock.is_empty()||!self.nonclique_rows.is_empty()||!self.stock_rows_with_links.is_empty()||!self.mixed_class_proposals.is_empty() } }
#[derive(Debug, Clone)]
pub struct Labels { pub semantic:Vec<usize>, pub instance:Vec<Vec<u8>>, pub bottom:Vec<u8>, pub features:Vec<Feature>, pub audit:LabelAudit }
impl Labels {
    pub fn parse(json:&str, name:&str, ids:&[u64])->Result<Self> {
        let mut entries:Vec<(String,RawLabels)>=serde_json::from_str(json)?;
        ensure!(entries.len()==1 && entries[0].0==name,"label sample ID mismatch");
        let (_,raw)=entries.pop().unwrap();
        let n=ids.len();
        ensure!(n>0 && raw.seg.len()==n && raw.bottom.len()==n && raw.inst.len()==n,"label dimensions");
        ensure!(raw.inst.iter().all(|r|r.len()==n && r.iter().all(|&x|x<=1)),"invalid instance matrix");
        let semantic=(0..n).map(|i|raw.seg.get(&i.to_string()).copied().context("missing semantic face row")).collect::<Result<Vec<_>>>()?;
        let bottom=(0..n).map(|i|raw.bottom.get(&i.to_string()).copied().context("missing bottom face row")).collect::<Result<Vec<_>>>()?;
        ensure!(semantic.iter().all(|&x|x<=STOCK) && bottom.iter().all(|&x|x<=1),"invalid label range");
        // Same row-order, whole-row overlap rejection, and first-linked-face class
        // as upstream parser_label. No diagonal synthesis, no transitive closure.
        let mut used=vec![false;n]; let mut features=Vec::new(); let mut audit=LabelAudit::default();
        for i in 0..n {
            let rows:Vec<_>=(0..n).filter(|&j|raw.inst[i][j]==1).collect();
            if semantic[i]!=STOCK && raw.inst[i][i]==0 { audit.missing_diagonal.push(i); }
            if semantic[i]==STOCK && !rows.is_empty() { audit.stock_rows_with_links.push(i); }
            if rows.iter().any(|&j|raw.inst[j]!=raw.inst[i]) { audit.nonclique_rows.push(i); }
            if rows.is_empty() || rows.iter().any(|&j|used[j]) {continue;}
            let class_id=semantic[rows[0]];
            // Upstream feature metrics have only 24 slots; a stock proposal
            // cannot be measured with that convention and must be explicit error.
            ensure!(class_id!=STOCK,"upstream label parser produced stock instance");
            if rows.iter().any(|&j|semantic[j]!=class_id) { audit.mixed_class_proposals.push(i); }
            for &j in &rows {used[j]=true;}
            let mut face_ids:Vec<_>=rows.iter().map(|&j|ids[j]).collect();
            let mut bottom_face_ids:Vec<_>=rows.iter().filter(|&&j|bottom[j]==1).map(|&j|ids[j]).collect();
            face_ids.sort_unstable(); bottom_face_ids.sort_unstable();
            features.push(Feature{class_id,face_ids,bottom_face_ids});
        }
        audit.unassigned_nonstock=(0..n).filter(|&i|semantic[i]!=STOCK&&!used[i]).collect();
        Ok(Self{semantic,instance:raw.inst,bottom,features,audit})
    }
}
pub fn partition(text:&str)->Result<Vec<String>> {
    let names:Vec<_>=text.lines().map(str::trim).filter(|s|!s.is_empty()).map(str::to_owned).collect();
    ensure!(!names.is_empty(),"empty partition");
    ensure!(names.iter().all(|s|s.chars().all(|c|c.is_ascii_alphanumeric()||c=='_'||c=='-')),"invalid partition ID");
    ensure!(names.iter().collect::<HashSet<_>>().len()==names.len(),"duplicate partition ID");
    Ok(names)
}
/// Dataset-local row IDs, *not* persistent CAD TopologyIds.
pub fn graph_from_value(value:Value)->Result<GraphInput> {
    let n=value["graph"]["num_nodes"].as_u64().context("missing num_nodes")?;
    ensure!(n<=crate::model::MAX_STREAM_FACES as u64,"face count exceeds supported limit");
    GraphInput::from_upstream_json(&serde_json::to_string(&value)?,(0..n).collect())
}
pub fn visit_graphs<R:Read,F:FnMut(String,Value)->Result<()>>(reader:R, mut callback:F)->Result<()> {
    struct Rows<'a,F>(&'a mut F);
    impl<'de,F:FnMut(String,Value)->Result<()>> Visitor<'de> for Rows<'_,F> {
        type Value=();
        fn expecting(&self,f:&mut fmt::Formatter<'_>)->fmt::Result{ write!(f,"array of [sample ID, graph]") }
        fn visit_seq<A:SeqAccess<'de>>(self,mut seq:A)->std::result::Result<(),A::Error>{
            while let Some((name,value))=seq.next_element::<(String,Value)>()? {
                (self.0)(name,value).map_err(de::Error::custom)?;
            }
            Ok(())
        }
    }
    let mut d=serde_json::Deserializer::from_reader(reader);
    d.deserialize_seq(Rows(&mut callback))?; d.end()?; Ok(())
}
