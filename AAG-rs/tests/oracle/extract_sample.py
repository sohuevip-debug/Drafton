"""Test-only extraction of upstream's checked-in STEP and original labels."""
import json
import pathlib
import shutil
import sys
up=pathlib.Path(sys.argv[1]).resolve()
root=pathlib.Path(sys.argv[2]).resolve()
sys.path.insert(0,str(up/"dataset"))
from AAGExtractor import AAGExtractor
(root/"aag").mkdir(parents=True,exist_ok=True)
(root/"labels").mkdir(exist_ok=True)
schema=json.loads((up/"feature_lists/all.json").read_text())
data=AAGExtractor(up/"dataset/test.step",schema).process()
assert data["graph"]["num_nodes"]==27
(root/"aag/graphs.json").write_text(json.dumps([["test",data]],allow_nan=False))
shutil.copy(up/"weights/attr_stat.json",root/"aag/attr_stat.json")
shutil.copy(up/"dataset/test.json",root/"labels/test.json")
(root/"partition.txt").write_text("test\n")
