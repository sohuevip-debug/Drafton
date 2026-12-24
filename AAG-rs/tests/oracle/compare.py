"""TEST ONLY: run upstream unchanged and compare Rust CPU logits.
No Python dependency in Cargo, executable, or deployment.
"""
import json
import os
import pathlib
import subprocess
import sys
import tempfile

import torch
import dgl

upstream = pathlib.Path(sys.argv[1]).resolve()
binary = pathlib.Path(sys.argv[2]).resolve()
sys.path.insert(0, str(upstream))
from models.inst_segmentors import AAGNetSegmentor

torch.set_num_threads(1)
torch.manual_seed(0)
model = AAGNetSegmentor(
    num_classes=25, arch="AAGNetGraphEncoder", edge_attr_dim=12,
    node_attr_dim=10, edge_attr_emb=64, node_attr_emb=64,
    edge_grid_dim=0, node_grid_dim=7, edge_grid_emb=0, node_grid_emb=64,
    num_layers=3, delta=2, mlp_ratio=2, drop=0.25, drop_path=0.25,
    head_hidden_dim=64, conv_on_edge=False, use_uv_gird=True,
    use_edge_attr=True, use_face_attr=True,
)
weights = upstream / "weights/weight_on_MFInstseg.pth"
model.load_state_dict(torch.load(weights, map_location="cpu"), strict=True)
model.eval()
stats = json.loads((upstream / "weights/attr_stat.json").read_text())

def norm(x, k):
    mean = torch.tensor(stats["mean_" + k + "_attr"], dtype=torch.float64)
    std = torch.tensor(stats["std_" + k + "_attr"], dtype=torch.float64)
    std[std < 1e-8] = 1.
    # upstream in-place casts after each operation.
    x -= mean
    x /= std
    return x

for n, src, dst in [(2,[0,1],[1,0]),(4,[0,1,2,1,3,2],[1,0,1,2,2,3]),(4,[0,1,0],[1,2,2])]:
    g = dgl.graph((src,dst),num_nodes=n)
    fa = torch.rand(n,10)
    ea = torch.rand(len(src),12)
    grid = torch.rand(n,7,5,5) * 2 - 1
    g.ndata["x"] = norm(fa.clone(),"face")
    g.edata["x"] = norm(ea.clone(),"edge")
    g.ndata["grid"] = grid
    ids = [100 + 3*i for i in range(n)][::-1]
    data = dict(face_ids=ids,face_attr=fa.tolist(),edge_src=src,edge_dst=dst,
                edge_attr=ea.tolist(),face_grid=grid.reshape(n,-1).tolist())
    with torch.no_grad():
        a,b,c=model(g)
    with tempfile.TemporaryDirectory() as d:
        f=pathlib.Path(d)/"graph.json"
        f.write_text(json.dumps(data))
        got=json.loads(subprocess.check_output([str(binary),str(weights),str(f)],text=True))
    assert got["face_ids"]==ids
    for key,expected in [("semantic_logits",a),("instance_logits",b[0]),("bottom_logits",c)]:
        actual=torch.tensor(got[key])
        diff=(actual-expected).abs().max().item()
        print(f"N={n}, E={len(src)} {key}: max_abs={diff:.8g}",flush=True)
        torch.testing.assert_close(actual,expected,rtol=1e-4,atol=2e-4)
    assert torch.equal(torch.tensor(got["semantic_logits"]).argmax(1),a.argmax(1))
    assert torch.equal(torch.tensor(got["instance_logits"])>0,b[0]>0)
    assert torch.equal(torch.tensor(got["bottom_logits"])>0,c>0)
