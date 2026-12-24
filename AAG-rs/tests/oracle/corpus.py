"""Offline reference only: original AAGNet forward + original proposal function.
Stream archive and write JSONL in archive order; no Python production dependency.
"""
import ast
import json
import pathlib
import sys
import torch
import dgl
import ijson
import numpy as np

upstream, root, partition, tier, dest = sys.argv[1:]
upstream, root = pathlib.Path(upstream).resolve(), pathlib.Path(root)
sys.path.insert(0, str(upstream))
from models.inst_segmentors import AAGNetSegmentor
torch.set_num_threads(1)
m = AAGNetSegmentor(num_classes=25, arch="AAGNetGraphEncoder", edge_attr_dim=12,
    node_attr_dim=10, edge_attr_emb=64, node_attr_emb=64, edge_grid_dim=0,
    node_grid_dim=7, edge_grid_emb=0, node_grid_emb=64, num_layers=3, delta=2,
    mlp_ratio=2, drop=.25, drop_path=.25, head_hidden_dim=64, conv_on_edge=False,
    use_uv_gird=True, use_edge_attr=True, use_face_attr=True)
m.load_state_dict(torch.load(upstream/"weights/weight_on_MFInstseg.pth",map_location="cpu"),strict=True)
m.eval()
stats=json.loads((root/"aag/attr_stat.json").read_text())
# Execute only the unchanged upstream postprocessing definitions, not its CLI
# (which has hard-coded dataset paths and a CUDA-only configuration).
source=ast.parse((upstream/"engine/inst_test_per_feature_metric.py").read_text())
nodes=[n for n in source.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in {"FeatureInstance","post_process","parser_label"}]
ns={"np":np,"EPS":1e-6}
exec(compile(ast.Module(body=nodes,type_ignores=[]),"<upstream feature postprocess>","exec"),ns)
names=pathlib.Path(partition).read_text().splitlines()
names=[x.strip() for x in names if x.strip()]
limit={"sample":1,"100":100,"1000":1000,"all":len(names)}[tier]
assert len(names)>=limit and len(set(names))==len(names)
selected=set(names[:limit])
seen=set()
def norm(x,k):
    mean=torch.tensor(stats["mean_"+k+"_attr"],dtype=torch.float64)
    std=torch.tensor(stats["std_"+k+"_attr"],dtype=torch.float64)
    std[std<1e-8]=1.
    x-=mean;x/=std
    return x
with open(root/"aag/graphs.json","rb") as inp,open(dest,"w") as out,torch.no_grad():
    for name,data in ijson.items(inp,"item",use_float=True):
        if name not in selected:continue
        assert name not in seen
        seen.add(name)
        n=data["graph"]["num_nodes"]
        src,dst=data["graph"]["edges"]
        g=dgl.graph((src,dst),num_nodes=n)
        g.ndata["x"]=norm(torch.tensor(data["graph_face_attr"],dtype=torch.float32),"face")
        g.edata["x"]=norm(torch.tensor(data["graph_edge_attr"],dtype=torch.float32).reshape(-1,12),"edge")
        g.ndata["grid"]=torch.tensor(data["graph_face_grid"],dtype=torch.float32)
        a,b,c=m(g)
        feats=ns["post_process"]((a,b,c),.5,.5)
        bot=c.sigmoid().reshape(-1)>.5
        feat_rows=[dict(class_id=int(x.name),face_ids=sorted(int(i) for i in x.faces),
                         bottom_face_ids=sorted(int(i) for i in x.faces if bot[int(i)])) for x in feats]
        label_id,label=json.loads((root/"labels"/(name+".json")).read_text())[0]
        assert label_id==name
        sem=np.array([label["seg"][str(i)] for i in range(n)])
        bottom=np.array([label["bottom"][str(i)] for i in range(n)])
        truth=ns["parser_label"]([label["inst"]],sem,bottom)
        label_rows=[dict(class_id=int(x.name),face_ids=sorted(int(i) for i in x.faces),
                         bottom_face_ids=sorted(int(i) for i in x.faces if bottom[int(i)]==1)) for x in truth]
        out.write(json.dumps(dict(sample=name,label_features=label_rows,prediction=dict(face_ids=list(range(n)),
             semantic_logits=a.tolist(),instance_logits=b[0].tolist(),bottom_logits=c.tolist()),features=feat_rows),allow_nan=False)+"\n")
        if len(seen)%100==0: print("reference:",len(seen),flush=True)
assert seen==selected, f"missing {len(selected-seen)} graphs"
