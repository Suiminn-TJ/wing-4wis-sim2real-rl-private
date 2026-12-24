"""Personal drawings in the wall consistency sandbox. No actuator endpoints."""
import argparse
from datetime import datetime
from functools import lru_cache
from pathlib import Path
from unittest.mock import patch
from contextlib import nullcontext
import numpy as np
import v5_one
from common import load,sha,write
from v5_task import Y,Rejection
from v5_prepare import identity
from one import named as previous_named
from plan_wall import W,SPEC,lookup,verify,BASIC,TYPICAL,STRESS,METHODS,WITH_RAYS
from study_wall import simulate
import sweep_study as sw
import reach_study as reach
import auto_study as auto
import qualify as qual
import mount_roll as mr
import integrity_study as ig
import travel_study as ds
import travel_run
import field_study as fleet
import common_study as common_sensor
import common_axis as shared
import distance_trial as extended
import phase_study as phase
import corner_study as corner
import joined_study as joined
import arrival_study as arrival
import tour_study as tour
import wheel_spec as axle
from wheel_pivot import prepare as wheel_plan
import ride_spec as ride
import flow_spec as flow
SMOOTH_NAMES={"X17F":"同机标定 · 进点定向与滤波","X17G":"同机标定 · 转身调度与滤波","X17B":"同机标定 · 分步转身","Z17F":"独立设备 · 进点定向与滤波",
              "X17H":"同机 · 仅改转身控制","X17L":"同机 · 仅改自由段规划","X17J":"同机 · 联合转身",
              "X34J":"同机 · 联合转身","Z17J":"独立设备 · 联合转身"}
SMOOTH={code:code[0]+"17" for code in SMOOTH_NAMES}
FLOW=("Z17J","X17J","X34J","X17L")
PIVOT_CONTROL=("Z17J","X17J","X34J","X17H")
WHEEL_VARIANTS=("AXLE","X17W","X17G","X17B","X17H","X20W","X24W","X34W",*FLOW)
import arrival_plan,entry_modes
SWEEP_RADII={"X20A":2.0,"X24A":2.4,"X20W":2.0,"X24W":2.4,"X34W":3.4}
DRAW_MODES={k:entry_modes.ENGINE[v] for k,v in entry_modes.NAMES.items()}
ADVANCED=("A","AXLE",*DRAW_MODES)
ALL_APPROACH=(*ADVANCED,*arrival.VARIANTS,*SWEEP_RADII,*SMOOTH,"X17W")
import drawing_mode

ROLES={**SMOOTH,"X17W":"X17",**dict.fromkeys(SWEEP_RADII,"X17"),**{k:joined.VARIANTS[v] for k,v in arrival.VARIANTS.items()},**joined.VARIANTS,**extended.VARIANTS,**phase.VARIANTS,**{k:phase.VARIANTS[v] for k,v in corner.VARIANTS.items()}}

PERSONAL=W/"personal"
CHECK_OFFSETS={**ig.OFFSETS,**ds.OFFSETS,**shared.FIXED}
VETO=("I17","D17")
TURN=("O",*ADVANCED,"K",*auto.METHODS,*qual.METHODS,*ROLES,"X17","Z17",*VETO)
SWEEPS=("G","U","R",*reach.DISTANCE,*auto.METHODS,*qual.METHODS,*ROLES,"X17","Z17",*VETO)
SCAN_PROFILES=(*sw.SETTINGS,"joint_drive","rolling_mount",*CHECK_OFFSETS)
RANGES={**SWEEP_RADII,**{m:int(m[1:3])/10 for m in SMOOTH},"X17W":1.7,"X17A":1.7,"X34A":3.4,**{name:float(name[1:3])/10 for name in joined.VARIANTS},"X17C":1.7,"Z17C":1.7,"X17P":1.7,"Z17P":1.7,**reach.DISTANCE,**auto.DISTANCE,**qual.METHODS,"Z34":3.4,"X34":3.4,"X17":1.7,"Z17":1.7,"I17":1.7,"D17":1.7}
CODES={**{k:"WALL-"+k for k in SMOOTH},"AXLE":"V5-WHEEL","X17W":"WALL-X17W",**DRAW_MODES,**{k:"WALL-"+k for k in SWEEP_RADII},"A":"V5-ENTRY","X17A":"WALL-X17A","X34A":"WALL-X34A","O":"V5-OMNI+","X17M":"WALL-X17M","Z17M":"WALL-Z17M","X34M":"WALL-X34M","Z34M":"WALL-Z34M","X17C":"WALL-X17C","Z17C":"WALL-Z17C","X17P":"WALL-X17P","Z17P":"WALL-Z17P","Z34":"WALL-Z34","X34":"WALL-X34","X17":"WALL-X17","I17":"WALL-I17","D17":"WALL-D17","Z17":"WALL-Z17","V17":"WALL-V17","V34":"WALL-V34","L34":"WALL-L34","K17":"WALL-K17","K34":"WALL-K34","R24":"WALL-R24","R34":"WALL-R34","G":"WALL-G","U":"WALL-U","R":"WALL-R","J":"WALL-J","K":"WALL-K","JC":"WALL-JC","H":"WALL-H","S":"YAW-S","N":"V5-OMNI","W":"WALL-W","Y":"WALL-Y","F":"YAW-F"}
CODES["OMNI"]="WALL-OMNI"  # V5-OMNI in the old archive means the original reference.
LABELS={v:k for k,v in CODES.items()}
OMNI_PROFILES=("same_zero","same_m3","same_p3","check_zero","check_m3","check_p3")

def resolve_default(raw,profile,variant):
    """One controller. Only a device arrow on this scanner needs the shared extrinsic."""
    if variant!="OMNI":return profile,variant
    if profile not in OMNI_PROFILES:
        raise ValueError("冻结版只接受已登记的雷达安装工况。")
    if not isinstance(raw,dict) or not isinstance(raw.get("heading_constraints",[]),list):
        raise ValueError("请检查路径和姿态区间。")
    device=any(isinstance(h,dict) and h.get("axis")=="device" for h in raw.get("heading_constraints",[]))
    if device and profile.startswith("same_"):
        return profile,"X17F"  # common_axis.task validates nominal +25 degrees.
    return profile.replace("same_","check_"),"Z17F"


def price_turns(scene,variant):
    """The UI, CLI and the recorded experiment call the same planner on the original drawing."""
    if variant in FLOW:
        from flow_plan import prepare
        out,edits=prepare(scene)
        notes=[dict(vertex=e["segment"],departure=i==0,turn_deg=float(np.degrees(e["theta1"]-e["theta0"])))
               for i,e in enumerate(out["legs"]) if e.get("wheel_pivot")]
        for change in edits:
            notes.append(dict(flow=True,first=change["first"],last=change["last"],target_deg=change["planned_deg"]))
        return out,notes
    full,notes=wheel_plan(scene,axle.POLICY)
    if variant!="X17B" or not notes:return full,notes
    from split_turn import prepare
    moving,edits=prepare(scene)
    if not edits:return full,notes
    turns={e["leg"]:e for e in edits}
    indices=[i for i,p in enumerate(full["legs"]) if p.get("wheel_pivot")]
    combined=[]
    for i,x in zip(indices,notes,strict=True):
        item=turns.get(i)
        if item:
            x=dict(x,turn_deg=item["remaining_deg"],enter_deg=item["approaching"]["angle"],
                   leave_deg=item["leaving"]["angle"],original_deg=item["turn_deg"])
        combined.append(x)
    return moving,combined

def recipe(profile,seed):
    stim=dict(kind="constant",deg=(-3 if seed%2 else 3))
    cfg=BASIC.copy()
    scan=TYPICAL.copy()
    mount={}
    if profile in CHECK_OFFSETS:
        for group in (ig.SEEDS,ds.SEEDS,fleet.SEEDS,common_sensor.SEEDS,common_sensor.STARTS,phase.SEEDS,arrival.SEEDS,tour.SEEDS,axle.SEEDS,ride.SEEDS,flow.SEEDS):
            if seed in group:stim["deg"]=3.*qual.session_sign(group.index(seed))
        for group in (corner.SEEDS,joined.SEEDS,joined.FIXED):
            if seed in group:
                i=group.index(seed)
                stim["deg"]=3.*qual.session_sign(i%5)*(1 if i<5 else -1)
        j=qual.recipe("drawing",seed,"V17","joint_drive",stim["deg"])
        j["sensor"]["drift_deg"]=CHECK_OFFSETS[profile]
        return {k:j[k] for k in ("config","sensor","extrinsic","stim","seed","direction")}
    if profile in ("joint_drive","rolling_mount"):
        mounting=profile=="rolling_mount"
        if mounting and seed in mr.FIXED:stim["deg"]=3.*qual.session_sign(mr.FIXED.index(seed))
        if not mounting and seed in qual.FIXED:
            i=qual.FIXED.index(seed)
            stim["deg"]=3.*qual.session_sign(i%5)*(1 if i<5 else -1)
        j=qual.recipe("drawing",seed,"V17","look_right" if mounting else profile,stim["deg"])
        if mounting:j["sensor"]["drift_deg"]=3.
        return {k:j[k] for k in ("config","sensor","extrinsic","stim","seed","direction")}
    if profile in sw.SETTINGS:
        timing=sw.SETTINGS[profile]
        stim["kind"]=timing["kind"]
        scan.update(**sw.h.MOUNT,cadence=1,lag_ms=timing["lag"])
        return dict(config=cfg,sensor=scan,extrinsic=dict(sw.h.EXTRINSIC),stim=stim,seed=seed,direction=timing["direction"])
    if profile in STRESS:
        p,s,mount=STRESS[profile]
        cfg.update(p)
        scan.update(s)
    elif profile=="D2":cfg=dict(layer="D2");stim=None
    elif profile in ("nominal","D2p"):stim=None
    elif profile=="bearing_3":pass
    elif profile=="bearing_5":stim["deg"]=5*(1 if stim["deg"]>0 else -1)
    elif profile in ("jump","rotated_map","decay"):stim["kind"]=profile
    elif profile=="age_220":cfg.update(pose_ms=140)
    elif profile=="late_fix":cfg.update(pose_ms=80)
    elif profile=="d3":
        cfg=dict(layer="D3")
        scan={}
    elif profile=="low_mu":cfg.update(mu=.3)
    else:raise ValueError("未知仿真条件")
    return dict(config=cfg,sensor=scan,extrinsic=mount,stim=stim,seed=seed)

@lru_cache(maxsize=1)
def profiles():
    return {k:recipe(k,0)["config"] for k in ("D2","bearing_3","rotated_map","jump","nominal","bearing_5","d3",
                *[k for k in SCAN_PROFILES if k!="sweep_unknown"],"late_fix","age_220","decay","low_mu",*STRESS)}

def calibrated(seed):
    """A session explicitly tied to a simulated +3 degree mounting error, never used on hardware."""
    import calibration as cal
    i=(seed-994101)%len(cal.CAL_SEEDS)
    if cal.CAL_SEEDS[i]==seed:i=(i+1)%len(cal.CAL_SEEDS)
    p=cal.HOME/"sessions"/("left_"+str(cal.CAL_SEEDS[i]))
    m=load(p.with_suffix(".json"))
    if m["key"]!=sha(cal.SPEC/"lock.json") or m["evidence"]!=sha(p.with_suffix(".npz")):
        raise ValueError("独立标定记录未通过校验。")
    fit=m["result"]
    if not fit.get("qualified") or fit["seed"]==seed:raise ValueError("独立标定不可用。")
    return dict(angle=fit["calibrated_mount_deg"],session=p.name,sha=sha(p.with_suffix(".json")),time=fit["source_s"])

def calibration_for(variant,seed,profile="rolling_mount"):
    variant=ROLES.get(variant,variant)
    if variant=="JC":return calibrated(seed)
    if variant not in ("Z17","X17"):return None
    if variant=="X17" and profile not in shared.FIXED:raise ValueError("X17 只适用于同一台雷达承担测距与任务朝向。")
    if profile not in ("rolling_mount",*fleet.FIXED,*shared.FIXED):raise ValueError("Z17 请选择安装角 +3°、−3° 或 0° 的标定对照工况。")
    i=(seed-mr.FIXED[0])%len(mr.CAL_SEEDS)
    if mr.CAL_SEEDS[i]==seed:i=(i+1)%len(mr.CAL_SEEDS)
    item=mr.fit_for(fleet.session_name(CHECK_OFFSETS.get(profile,3.),i))
    return dict(angle=item["calibrated_mount_deg"],session=item["session"],time=item["duration_s"],sha=item["digest"])

def personal(raw,profile,variant,seed,dest,*,movie=False):
    if type(seed) is not int or not 0<=seed<2**31:raise ValueError("仿真种子超出范围")
    submitted=profile if variant=="OMNI" else None
    profile,variant=resolve_default(raw,profile,variant)
    if variant not in CODES or profile not in profiles():raise ValueError("未知方法或条件")
    if variant in ("O",*ADVANCED) and profile!="D2" or profile=="D2" and variant not in ("O",*ADVANCED,"N"):
        raise ValueError("精确定位请选择手绘规划或同规划选模对照，组合扰动请选墙面校正方案。")
    if (profile in SCAN_PROFILES)!=(variant in SWEEPS):
        raise ValueError("逐束测距试验请选择逐束扫描方法和对应工况。")
    role=ROLES.get(variant,variant)
    if role=="Z17" and profile not in ("rolling_mount",*fleet.FIXED,*shared.FIXED):raise ValueError("Z17 需要有对应独立记录的同一安装状态。")
    if (profile in shared.FIXED and role not in shared.METHODS) or (role=="X17" and profile not in shared.FIXED):
        raise ValueError("同机工况仅适用于 V17、Z17、X17。X17 要求同一台雷达。")
    if profile=="rolling_mount" and role not in ("V17","Z17",*VETO):raise ValueError("请选 V17、Z17、I17 或 D17。")
    if profile in CHECK_OFFSETS and role not in ("V17","Z17","X17",*VETO):raise ValueError("方向一致性试验请选择 V17、I17、D17 或对应的 Z17。")
    if variant in VETO and profile in ("sweep_120","sweep_140"):raise ValueError("方向一致性试验限定 100 ms 逐束扫描。")
    if profile=="d3" and variant in ("F","S","K"):raise ValueError("D3 请选原版全向、J、H、W 或 Y。")
    if variant=="JC" and profile!="unknown_mount":raise ValueError("独立标定仅适用于相同安装状态的外参漏标仿真。")
    rec=recipe(profile,seed)
    if variant in RANGES and RANGES[variant]!=1.7:rec["sensor"]["range_m"]=RANGES[variant]
    name=CODES[variant]
    sensor=dict(rec)
    cal=calibration_for(variant,seed,profile)
    if cal:sensor["extrinsic"]=dict(sensor["extrinsic"],yaw=cal["angle"])
    compile_native=v5_one.compile_task
    assess_native=v5_one.assess
    def assess_local(sc,row,tape):
        native=assess_native(sc,row,tape)
        if profile not in shared.FIXED:return native
        result,axes=shared.score(sc,tape,native,sensor["sensor"],dest.name)
        write(dest/"original_exam.json",native)
        write(dest/"physical_axis.json",axes)
        return result
    plans=[]
    corners=[]
    wheel_edits=[]
    def compile_local(input_task):
        if profile in shared.FIXED:input_task=shared.task(input_task,role,sensor["extrinsic"]["yaw"])
        sc=compile_native(input_task)
        if variant not in TURN:return sc
        from anticipation import prepared
        result,edits=prepared(sc)
        if variant in ("O",*ALL_APPROACH,*corner.VARIANTS,*joined.VARIANTS):
            transform=corner.revise if variant in corner.VARIANTS else arrival_plan.prepare if variant in ALL_APPROACH else joined.joined
            result,added=transform(result)
            corners.extend(added)
        if variant in WHEEL_VARIANTS:
            result,extra=price_turns(result,variant)
            wheel_edits.extend(extra)
        plans.extend(edits)
        return result
    def episode(sc,config,sd,method):
        assert config==rec["config"] and method==name and sd==seed
        compute=simulate
        if variant in ("G","U","R"):compute=sw.simulate
        if variant in RANGES:compute=reach.longer
        if variant in qual.METHODS:compute=qual.integrated
        if variant in ("J","K","JC"):
            from profile_wall import surface_sim
            compute=surface_sim
        job=dict(sensor,method=variant,profile=profile)
        if variant in VETO or profile in ds.OFFSETS:compute=travel_run.run
        if role in ("Z17","X17"):
            compute=extended.simulate if variant in extended.VARIANTS else common_sensor.simulate if profile in shared.FIXED else mr.run
            job["cal_session"]=cal["session"]
            if variant in (*phase.VARIANTS,*corner.VARIANTS):
                compute=phase.integrate
                job["method"]=corner.VARIANTS.get(variant,variant)
                job["tag"]="personal__"+job["method"]
        if variant=="L34":job["shape"]="bounded"
        if variant in ("O","A","AXLE"):row,a=drawing_mode.simulate(sc,config,sd)
        elif variant in DRAW_MODES:
            row,a=entry_modes.simulate(sc,config,sd,entry_modes.NAMES[variant])
        elif variant in SWEEP_RADII:
            import support_range
            job["tag"]="personal__"+variant
            row,_,a=support_range.simulate(sc,job)
        elif variant in SMOOTH:
            import innovation,pivot_motion
            job["method"]="X34M" if variant=="X34J" else role+"M"
            job["tag"]="personal__"+job["method"]
            secondary=pivot_motion.apply() if variant in PIVOT_CONTROL else nullcontext(None)
            with innovation.apply("combined") as unit,secondary as pivots:
                row,_,a=joined.run_plan(sc,job)
            if pivots is not None:
                a["pivot_motion"]=np.asarray(pivots,dtype=float).reshape(-1,11)
                row["pivot_control"]=pivot_motion.validate(pivots,"joint")
            a["adjust_clock"]=np.asarray(unit.timeline)
            row["innovation"]=innovation.check(a,"combined")
        elif variant in (*joined.VARIANTS,*arrival.VARIANTS,"X17W"):
            job["method"]="X17M" if variant=="X17W" else arrival.VARIANTS.get(variant,variant)
            job["tag"]="personal__"+job["method"]
            row,_,a=joined.run_plan(sc,job)
        else:row,_,a=compute(sc,job)
        if variant in (*SMOOTH,*WHEEL_VARIANTS):
            from study import physical
            from common import objhash
            row.update(actuation_sha=physical(a),motion_plan_sha=objhash(sc))
        if variant in WHEEL_VARIANTS:row["wheel_plan"]=wheel_edits
        if corners:row["corner_plan"]=corners
        if cal:row["external_calibration"]=cal
        if submitted:
            row["frozen_control"]=dict(name="V5-OMNI",profile=submitted,variant=variant,
                calibration=cal["session"],shared=variant=="X17F")
        if variant in TURN:row["advance_planning"]=plans
        row.update(method=name,signal_recipe=sensor,uses_scan=variant in ("J","K","JC",*SWEEPS) or variant in WITH_RAYS or config["layer"]=="D3")
        # Include the exact sensor/offset condition in the parent's pairing key.
        row["profile"]=dict(config,wall_recipe=rec)
        return row,a
    def current():
        import surface_plan
        return dict(identity(),wall=sha(SPEC/"lock.json"),surface=sha(surface_plan.SPEC/"lock.json"),
                    approach=sha(W/"approach_trial/spec/lock.json"),mount=sha(W/"mount_trial/spec/lock.json"),sweep=sha(sw.SPEC/"lock.json"),reach=sha(reach.SPEC/"lock.json"),auto=sha(auto.SPEC/"lock.json"),qualification=sha(qual.SPEC/"lock.json"),rolling_mount=sha(mr.SPEC/"lock.json"),direction=sha(ig.SPEC/"lock.json"),travel=sha(ds.SPEC/"lock.json"),calibrated=sha(fleet.SPEC/"lock.json"),extended=sha(extended.SPEC/"lock.json"),sampling=sha(phase.SPEC/"lock.json"),bend=sha(corner.SPEC/"lock.json"),joint=sha(joined.SPEC/"lock.json"),
                    allocation=sha(W/"pivot_motion.py"),schedule=sha(W/"flow_plan.py"),filtering=sha(W/"innovation.py"),sharing=sha(W/"split_turn.py"),
                    wheel=sha(W/"wheel_pivot.py"),steering=sha(W/"wheel_yaw.py"),drawing=sha(W/"drawing_mode.py"),mode=sha(W/"entry_modes.py"),range_sweep=sha(W/"support_range.py"),arrival=sha(W/"arrival_plan.py"),runner=sha(__file__))
    with patch.object(v5_one,"assess",assess_local),patch.object(v5_one,"compile_task",compile_local),patch.object(v5_one,"episode",episode),patch.object(v5_one,"identity",current),patch.object(v5_one,"profiles",profiles):
        scene,z=v5_one.run(raw,profile,name,seed,dest,movie=False)
    if plans:write(dest/"planned_yaw.json",plans)
    if z["failure"]=="blocked_start":
        from placement import guide
        with np.load(dest/"run.npz") as a:
            advice=guide(scene,rec["config"],a)
        if advice:
            write(dest/"placement.json",advice)
            print(advice["text"])
    if movie:
        from movie_wall import personal_movie
        personal_movie(dest)
    return scene,z

def named(text,building="T2A"):
    if text=="DeviceRight":return qual.example()
    if text.startswith("P10_") and text[4:].isdigit():
        import surface_plan,confirm
        flow_file=flow.SPEC/"tasks"/(text+".json")
        if flow_file.is_file():return load(flow_file)
        ride_file=ride.SPEC/"tasks"/(text+".json")
        if ride_file.is_file():return load(ride_file)
        wheel_file=axle.SPEC/"tasks"/(text+".json")
        if wheel_file.is_file():return load(wheel_file)
        inspection=tour.SPEC/"tasks"/(text+".json")
        if inspection.is_file():return load(inspection)
        extra=arrival.SPEC/"tasks"/(text+".json")
        if extra.is_file():return load(extra)
        final=joined.SPEC/"tasks"/(text+".json")
        if final.is_file():return load(final)
        difficult=corner.SPEC/"tasks"/(text+".json")
        if difficult.is_file():return load(difficult)
        prospect=phase.SPEC/"tasks"/(text+".json")
        if prospect.is_file():return load(prospect)
        common_file=common_sensor.SPEC/"tasks"/(text+".json")
        if common_file.is_file():return load(common_file)
        if (fleet.SPEC/"scenes"/(text+".json")).is_file():return fleet.scene(text,False)["input"]
        if (qual.SPEC/"scenes"/(text+".json")).is_file():return qual.scene(text,False)["input"]
        if (sw.SPEC/"scenes"/(text+".json")).is_file():return sw.scene(text)["input"]
        if (confirm.SPEC/"scenes"/(text+".json")).is_file():return confirm.scene(text)["input"]
        if any((loc/"scenes"/(text+".json")).is_file() for loc in (SPEC,surface_plan.SPEC)):
            return surface_plan.lookup(text)["input"]
    return previous_named(text,building)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("path",nargs="?",default="P1")
    p.add_argument("--map",default="T2A")
    p.add_argument("--variant",choices=tuple(CODES),default="OMNI")
    p.add_argument("--seed",type=int,default=994101)
    p.add_argument("--profile",choices=tuple(profiles()))
    p.add_argument("--movie",action="store_true")
    p.add_argument("--out",type=Path)
    a=p.parse_args()
    if a.profile is None:a.profile="same_zero" if a.variant=="OMNI" else "rolling"
    import confirm,calibration
    print("Verified",corner.verify(),ds.verify(),calibration.verify())
    dest=a.out or PERSONAL/(datetime.now().strftime("%Y%m%d-%H%M%S-%f")+"_"+a.variant)
    if not dest.is_absolute():dest=W/dest
    print("Output",dest)
    try:
        sc,z=personal(named(a.path,a.map),a.profile,a.variant,a.seed,dest,movie=a.movie)
        print("released",z["released"],"sensor",load(dest/"run.json").get("alignment",{}))
        if not z["ok"]:raise SystemExit(1)
    except ValueError as ex:
        p.error(str(ex))
    except Rejection as ex:
        print("Rejected",ex.record)
        raise SystemExit(2)
