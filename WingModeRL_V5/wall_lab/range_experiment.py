"""Predeclared independent comparison of usable range and joint control before the fresh motion rollout."""
import flow_spec as d
from flow_spec import load,write,sha,W,SPEC
from functools import lru_cache

ROOT=W/"scan_range"
E=ROOT/"evidence"
OUT=ROOT/"runs"
PLAN=ROOT/"design.json"
LOSS=("P10_1341102","P10_1341108","P10_1341110")
TEST=d.NEW
CHECK=d.w.NEW
RADII=(17,20,24,34)

def design():
    todo=[]
    for q in d.jobs():
        kind=q["stage"]
        if kind==TEST:methods,radii=("A","J"),(17,34)
        elif kind==CHECK and q["scene"] in LOSS:methods,radii=("A","W"),RADII
        else:continue
        for m in methods:
            for radius in radii:
                todo.append(dict(stage=kind,scene=q["scene"],seed=q["seed"],method=m,dm=radius))
    assert len(todo)==720 and sum(t["dm"]==17 for t in todo)==330
    return dict(register=sha(__file__),flow=sha(SPEC/"lock.json"),earlier=sha(d.w.SPEC/"lock.json"),
          controller=sha(W/"flow_study.py"),grid=sha(W/"support_range.py"),work=todo,
          sample="Diagnostic sample of three drawings previously lost with X17A. Include five paired starts and both A and W at all four ranges. Replay the last failed scan with the identical history for each lost run. Record all full closed-loop outcomes. No population claim from diagnostics.",
          test="All 30 fresh_flow drawings, 5 paired starts, A vs J and 1.7 vs 3.4 m crossed. No other change to the scanner, task, mechanics or acceptance rules. Compare outcomes and matched successful runs with the same 10000 route and start resamples as flow_review. Do not replace short-range evidence. These distances are hypothetical usable first-return limits, not a hardware specification.")

@lru_cache(None)
def verify():
    assert load(PLAN)==design()
    return sha(PLAN)

if __name__=="__main__":
    if not PLAN.exists():write(PLAN,design())
    print(verify())
