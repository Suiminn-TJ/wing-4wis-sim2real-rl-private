"""End-to-end comparison of V5-ENTRY with the unchanged V5-OMNI runs on the same D2 routes and starts."""
import pandas as pd
from v5_stats import paired
from common import load,sha,write,table
import arrival_direct as a
import drawing_check as d

def frame(directory,key):
    stamp=load(directory/"summary.json")
    assert stamp["lock"]==key and stamp["files"]["trials.csv"]==sha(directory/"trials.csv")
    return pd.read_csv(directory/"trials.csv",low_memory=False)

def verify():
    one=frame(d.E,d.verify())
    two=frame(a.E,a.verify())
    alias=one[one.method==d.PLUS].merge(two[two.method==d.PLUS],on=["stage","scene","seed"],validate="one_to_one")
    assert len(alias)==830 and alias.physical_sha_x.equals(alias.physical_sha_y) and alias.file_sha_x.equals(alias.file_sha_y)
    scores=[]
    effects=[]
    for stage,n in [("nominal",240),("regression",290),(d.EXTRA,300)]:
        x=one[(one.method==d.ORIG)&(one.stage==stage)]
        y=two[(two.method==a.NAME)&(two.stage==stage)]
        assert len(x)==len(y)==n
        tests=paired(y,x,stage,a.NAME,d.ORIG)
        for k in tests:
            if k["metric"]=="ok":print(stage,k["pairs"],k["both"],k["a_only"],k["b_only"],k["delta"],k["lower"],k["upper"])
        scores.extend(tests)
        for row in x.merge(y,on=["stage","scene","seed"],validate="one_to_one").itertuples():
            effects.append(dict(stage=stage,scene=row.scene,seed=row.seed,source=row.tag_x,variant=row.tag_y,
                before=row.failure_x,after=row.failure_y,gain=row.ok_y-row.ok_x,
                same_motion=int(row.physical_sha_x==row.physical_sha_y),release_before=row.released_x,release_after=row.released_y))
    out=d.W/"evidence"/"direct"
    table(out/"paired.csv",scores)
    table(out/"effects.csv",effects)
    write(out/"verification.json",dict(first=sha(d.E/"summary.json"),second=sha(a.E/"summary.json"),
        equivalent=len(alias),files={p.name:sha(p) for p in out.glob("*.csv")}))

if __name__=="__main__":verify()
