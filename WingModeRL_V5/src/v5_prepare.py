"""Pre-register the V5 evaluation. The controller is frozen before seeing any held-out outcomes."""
import argparse,copy,os,platform,sys,math,collections
from pathlib import Path
from time import perf_counter
import numpy as np
from common import ROOT, V4, HEAD, load, write, table, sha, objhash
from batch import check_lock
from v5_task import Y, Rejection, METHODS, map_spec, build_map, prior
from v5_cases import fixed, case
from v5_plan import compile_task, obstacle_distance, R

PROTOCOL=Y/"protocol"
SOURCES="v5_task.py v5_cases.py v5_plan.py v5_control.py v5_select.py v5_exam.py v5_run.py v5_prepare.py v5_batch.py".split()
EXTERNAL="common.py run_case.py sensing.py metrics.py distance.c physics_log.py batch.py plan.py scenes.py geometry.py".split()
P_SEEDS=tuple(range(810001,810011))
FIRST_DRAW=881900
SCAN=("D3","scan_short","scan_blind","scan_absent")
PARAMS=("D2p","position_mm_5","position_mm_15","position_mm_30","position_mm_50","yaw_deg_0p5",
  "yaw_deg_1p5","yaw_deg_3","yaw_deg_5","pose_ms_40","pose_ms_80","pose_ms_140","pose_ms_160",
  "pose_ms_240","tag_ticks_10","tag_ticks_20","rpm_sd_2","steer_sd_deg_2","steering_ms_60",
  "steering_ms_120","drive_ms_60","drive_ms_120","link_ms_40","link_ms_80","jitter_ms_100",
  "mu_0p65","mu_0p45","mu_0p3","mass_1p25","inertia_1p3","asym","mode_ms_200","combo_mild","combo_edge")
PROBES=("P1","P4","P7","P8","T7A","P10_"+str(FIRST_DRAW))
V5_BASE=("V5-OMNI","V5-OPT","V5-EQUAL")
THRESHOLDS=dict(success=.95,core=["P1","P3","P5"],core_rate=1.,max_collision=0,max_floor_violation=0,
                position_m=.05,angle_deg=3,spin_m=.05,rms_m=.02,return_s=1.8,rapid_returns=0,
                gain=.10,bootstrap=10000,bootstrap_seed=52210,age_s=.2,guard_m=.069,prestop_m=.053,
                max_time_s=135,stall_s=20)


def identity():
    return dict(v4_head=HEAD,v4_matrix=check_lock(),src={n:sha(Y/"src"/n) for n in SOURCES},
        upstream={n:sha(ROOT/"src"/n) for n in EXTERNAL},weights=load(ROOT/"protocol/matrix.lock.json")["weights"],
        wrapper=sha(Y/"run.sh"))


def verify(protocol=PROTOCOL):
    lock=load(protocol/"matrix.lock.json")
    if identity()!=lock["engine"]:raise RuntimeError("Engine has changed. Keep previous results and create a fresh protocol.")
    for fname,h in lock["entries"].items():
        if sha(protocol/fname)!=h:raise RuntimeError(f"File differs from prespecification: {fname}")
    return sha(protocol/"matrix.lock.json")


def sensed_scene(raw,full):
    """D3 planning can use building walls but not hidden obstacle locations."""
    bare=copy.deepcopy(raw)
    bare["map"]=map_spec(full["world"])
    bare["map"]["objects"]=[]
    sc=compile_task(bare)
    sc.update(world=full["world"],id=full["id"],input=raw,source_sha=objhash(raw),prior="walls_only")
    return sc


def disk_bound(raw):
    # Independent sufficient test for P10: even the full circumscribed disk fits at every station.
    w=build_map(raw["map"])
    v=raw["path"]
    bounds=[]
    for a,b in zip(v,v[1:]):
        n=math.ceil(math.dist(a,b)/.005)
        q=np.linspace(a,b,n+1)
        bounds.append(float(obstacle_distance(q,w).min()-R-math.dist(a,b)/(2*n)))
    return min(bounds)


def environment():
    import importlib.metadata as md
    import mujoco
    from physics_log import library
    return dict(python=sys.version,executable=sys.executable,platform=platform.platform(),cwd=str(Path.cwd()),
                package={k:md.version(k) for k in ("mujoco","scipy","onnxruntime","numpy","pandas","pillow","matplotlib")},
                library=sha(Path(library()._name)),cpu=next(l.split(":")[-1].strip() for l in Path("/proc/cpuinfo").read_text().splitlines() if "model name" in l))


def make(folder):
    if folder.exists():raise FileExistsError(f"Refusing to overwrite {folder}")
    folder.mkdir(parents=True)
    engine=identity()
    write(folder/"environment.json",environment())
    cfg=load(ROOT/"protocol/profiles.json")
    cfg["pose_ms_140"]=dict(layer="D2p",pose_ms=140)
    write(folder/"profiles.json",{k:cfg[k] for k in ("D2",*PARAMS,*SCAN)})
    allcases=fixed()
    candidates=[]
    previous=load(ROOT/"protocol/routes.lock.json")["eligible"]
    seen={objhash(case("P10_"+str(k))["path"]) for k in range(910001,910011)}
    seen.update(objhash(prior(k)["raw_xy"]) for k in previous)
    for seed in range(FIRST_DRAW,FIRST_DRAW+160):
        raw=case("P10_"+str(seed))
        lower=disk_bound(raw)
        h=objhash(raw["path"])
        accept=bool(lower>=.05 and h not in seen)
        candidates.append(dict(seed=seed,id=raw["id"],full_disk_lower_m=lower,eligible=accept,path_sha=h))
        if accept:
            allcases[raw["id"]]=raw
            seen.add(h)
        if sum(r["eligible"] for r in candidates)==30:break
    assert sum(r["eligible"] for r in candidates)==30
    assert PROBES[-1] in allcases
    table(folder/"draws.csv",candidates)
    allcases.update({n:case(n) for n in previous})
    jobs=[]
    checks=[]
    def group(stage,k,profiles,seeds,methods,source):
        for profile in profiles:
            for seed in seeds:
                for method in methods:
                    tag=f"{k}__{profile}__{seed}__{method}"
                    jobs.append(dict(stage=stage,scene=k,profile=profile,seed=seed,method=method,
                                     source=source,tag=tag))
    for name,raw in allcases.items():
        write(folder/"tasks"/(name+".json"),raw)
        tic=perf_counter()
        try:sc=compile_task(raw)
        except Rejection as r:
            print("reject",name,r.record["code"])
            write(folder/"reject"/(name+".json"),r.record)
            checks.append(dict(scene=name,eligible=0,label=raw["label"],**r.record))
            if not name.startswith("P11"):raise
            continue
        if name.startswith("P11"):raise AssertionError("Infeasible input was admitted: "+name)
        diff=name.startswith("T") and (np.shape(sc["knots"])!=np.shape(prior(name)["knots"]) or
            not np.allclose(sc["knots"],prior(name)["knots"],rtol=0,atol=1e-9))
        checks.append(dict(scene=name,label=sc["label"],eligible=1,gap_m=sc["min_ref_m"],length_m=sc["length_m"],
             expected_s=sc["estimated_s"],legs=len(sc["legs"]),n_arrows=len(sc["arrows"]),
             n_spins=sum(e["spin"] for e in sc["legs"]),plan_ms=(perf_counter()-tic)*1000,changed_from_v4=diff))
        src="scenes/"+name+".json"
        write(folder/src,sc)
        if name.startswith("T"):
            group("regression",name,["D2"],prior(name)["starts"],V5_BASE,src)
        else:
            group("nominal",name,["D2"],P_SEEDS[:5] if name.startswith("P10") else P_SEEDS,METHODS,src)
        if name in PROBES:
            seeds=P_SEEDS[:5] if not name.startswith("T") else prior(name)["starts"][:5]
            group("stress",name,PARAMS,seeds,V5_BASE[:2],src)
        if name in ("P1","P3","P4","P8"):
            bare=sensed_scene(raw,sc)
            f="sensed/"+name+".json"
            write(folder/f,bare)
            group("sensing",name,SCAN,P_SEEDS[:5],V5_BASE[:2],f)
    assert len(set(j["tag"] for j in jobs))==len(jobs)
    table(folder/"geometry.csv",checks)
    table(folder/"jobs.csv",jobs)
    counts=collections.Counter(j["stage"] for j in jobs)
    spec=dict(engine=engine,acceptance=THRESHOLDS,counts=counts,methods=METHODS,primary="nominal",
              scenarios=len(checks),unique_starts=len(set((a["scene"],a["seed"]) for a in jobs)),
              entries={str(p.relative_to(folder)):sha(p) for p in sorted(folder.rglob("*")) if p.is_file()})
    write(folder/"matrix.lock.json",spec)
    print("lock",verify(folder),dict(counts),len(jobs))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--out",type=Path,default=PROTOCOL)
    p.add_argument("--check-only",action="store_true")
    a=p.parse_args()
    if a.check_only:print("Verified",verify(a.out))
    else:make(a.out)
