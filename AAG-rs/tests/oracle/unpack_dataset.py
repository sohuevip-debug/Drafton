"""Test-only: extract only graph/stat/label files, never arbitrary archive paths."""
import pathlib, shutil, sys, tarfile, zipfile
src=pathlib.Path(sys.argv[1])
out=pathlib.Path(sys.argv[2])
out.mkdir(parents=True,exist_ok=True)
seen=set()
def save(name,stream):
    p=pathlib.PurePosixPath(name.replace("\\","/"))
    if p.name in ("graphs.json","attr_stat.json") and p.parent.name=="aag":
        dest=out/"aag"/p.name
    elif p.suffix==".json" and p.parent.name=="labels":
        dest=out/"labels"/p.name
    else:return
    if dest in seen:raise RuntimeError(f"duplicate dataset member {dest}")
    seen.add(dest);dest.parent.mkdir(exist_ok=True,parents=True)
    with dest.open("wb") as f:shutil.copyfileobj(stream,f)
if zipfile.is_zipfile(src):
    with zipfile.ZipFile(src) as z:
        for x in z.infolist():
            if not x.is_dir():
                with z.open(x) as f:save(x.filename,f)
elif tarfile.is_tarfile(src):
    with tarfile.open(src,"r|*") as t:
        for x in t:
            if x.isfile():
                with t.extractfile(x) as f:save(x.name,f)
else:
    raise RuntimeError("unsupported archive format; extract official data locally")
assert (out/"aag/graphs.json").exists(),"official JSON graph archive missing"
assert (out/"aag/attr_stat.json").exists(),"official statistics missing"
assert (out/"labels").is_dir(),"official labels missing"
