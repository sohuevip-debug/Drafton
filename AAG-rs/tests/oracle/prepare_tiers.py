"""Test-only: scan author corpus once, preserve original record order and values.
Each tier uses a prefix of original test.txt, not a random subset.
"""
import ijson,json,pathlib,sys
root,partition,out=map(pathlib.Path,sys.argv[1:])
names=[s.strip() for s in partition.read_text().splitlines() if s.strip()]
assert len(names)==9375 and len(set(names))==len(names)
ranks={name:i for i,name in enumerate(names)}
tiers=[("100",100),("1000",1000),("all",len(names))]
files={};counts={k:0 for k,_ in tiers};seen=set()
try:
    for k,_ in tiers:
        target=(out/k).resolve()
        (target/"aag").mkdir(parents=True,exist_ok=True)
        (target/"labels").symlink_to((root/"labels").resolve(),target_is_directory=True)
        (target/"aag/attr_stat.json").symlink_to((root/"aag/attr_stat.json").resolve())
        files[k]=(target/"aag/graphs.json").open("w")
        files[k].write("[")
    with (root/"aag/graphs.json").open("rb") as inp:
        for name,data in ijson.items(inp,"item",use_float=True):
            if name not in ranks:continue
            assert name not in seen,name
            seen.add(name)
            record=json.dumps([name,data],allow_nan=False,separators=(",",":"))
            for k,limit in tiers:
                if ranks[name]<limit:
                    files[k].write(("," if counts[k] else "")+record)
                    counts[k]+=1
    assert seen==set(names),f"missing {len(set(names)-seen)} corpus records"
    for k,limit in tiers:assert counts[k]==limit,(k,counts[k])
finally:
    for f in files.values():f.write("]");f.close()
print("Prepared held-out tiers:",counts,flush=True)
