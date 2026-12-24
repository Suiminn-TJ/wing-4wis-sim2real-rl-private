"""Two deliberately selected PPO interventions, with exact motion and pre-decision fingerprint checks."""
from functools import lru_cache
import argparse
from common import load,sha,objhash
from station_check import restore,write_branch
from study import physical
from mode_fork import m,Fork,simulate,prefix,RECORDS,d,fingerprint,code

ROOT=m.BASE/"clips"
# Largest positive time gain with PPO, and one of the losses due to the time watchdog.
EXAMPLES={
  "fork":("P10_1213209__D2__1219704","ENTRY-RL-41001",82),
  "saving":("P10_1213203__D2__1219703","ENTRY-RL-41003",44)
}
def names(key):
    base,fit,k=EXAMPLES[key]
    return base+"__"+fit,base+"__KEEP-"+fit[-5:]+"-"+str(k)

@lru_cache(maxsize=1)
def study_key():return m.verify()

@lru_cache(maxsize=2)
def collect(key,produce=False):
    request,control=names(key)
    _,_,i=EXAMPLES[key]
    sid=request+"__d"+str(i)
    j,=[x for x in m.jobs() if x["tag"]==request]
    h,x=m.result(j,study_key(),True)
    original=m.original(j["scene"],j["seed"])[2]
    source=RECORDS/(sid+".json")
    summary=load(source)
    event=summary["summary"]
    r,=[v for v in m.requests(j,h) if v["decision"]==i]
    assert summary["key"]["parent"]==h["evidence"] and summary["key"]["code"]==code()
    assert summary["checksum"]==objhash(event) and all(event[k]==v for k,v in r.items())
    assert event["prefix_sha"]==prefix(x,r) and event["keep_ok"]
    relation=dict(source=sha(source),parent=h["evidence"],tag=control,scene=objhash(original),fingerprint=event["prefix_sha"])
    dest=ROOT/control
    if produce and not dest.with_suffix(".json").exists():
        override=Fork(r)
        row,u=simulate(original,d.CONFIG,j["seed"],j["selector"],override)
        z=d.verify_score(original,row,u)
        assert prefix(u,r)==event["prefix_sha"] and override.visits==event["kept_decisions"]
        assert physical(u)==event["keep_state_sha"] and fingerprint(u["exam_delta_1e7"])==event["keep_truth_sha"]
        write_branch(dest,x,relation,row,z,u)
    alt,u=restore(dest,x)
    assert alt["expect"]==relation and physical(u)==event["keep_state_sha"]
    assert prefix(u,r)==event["prefix_sha"] and u["decision"][i,4]!=x["decision"][i,4]
    assert objhash(d.verify_score(original,alt["row"],u))==objhash(alt["stats"])
    for field in ("elapsed_s","failure","no_motion_s","switches","released","dense_rms_m"):
        assert event["keep_"+field]==alt["stats"][field]
    def get(tag,tape,meta):
        run=dict(meta["row"],method=tag.split("__")[-1],trace_sha=meta["evidence"],profile_id="D2",seed=j["seed"],
                 event=event,changed=(tag==control))
        return original,run,meta["stats"],tape
    return {request:get(request,x,h),control:get(control,u,alt)}

def unpack(tag):
    key,=[n for n in EXAMPLES if tag in names(n)]
    return collect(key)[tag]

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--build",action="store_true")
    args=p.parse_args()
    for name in EXAMPLES:
        items=collect(name,args.build)
        print(name,[(key,val[2]["failure"],val[2]["elapsed_s"]) for key,val in items.items()])
