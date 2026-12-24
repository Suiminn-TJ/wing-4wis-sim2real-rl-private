"""Read-only evidence + isolated personal simulations. No arbitrary paths, commands or device interfaces."""
import argparse
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
from http.server import ThreadingHTTPServer
from multiprocessing import get_context
from urllib.parse import urlsplit,unquote
import mimetypes,re,subprocess
from v5_task import Y,Rejection
import v5_server as core
from v5_advice import explain
from one_wall import resolve_default,OMNI_PROFILES,personal,PERSONAL,CODES,LABELS,profiles,RANGES,TURN,SWEEPS,ROLES,ADVANCED,ALL_APPROACH,DRAW_MODES
from travel_study import W,verify
import calibration,interruption,field_study,common_study,common_axis,corner_study
import joined_study as joined
import arrival_study as arrival
import tour_study as tour
from one_wall import price_turns,axle,WHEEL_VARIANTS,ride,flow
import arrival_plan
from placement import preview
from anticipation import prepared,invariants
from common import objhash,load
import numpy as np
from v5_prepare import sensed_scene
from replay_wall import registered,VIRTUAL,detail,packed

history=core.history
pairs=core.paired

def personal_detail(dest):
    data=detail(dest/"run")
    frozen=load(dest/"run.json").get("frozen_control")
    if frozen:
        data["replay"].update(method="WALL-OMNI",profile=frozen["profile"],frozen=frozen)
    return data

def simulate(raw,method,profile,seed,path):
    dest=PERSONAL/path.name
    try:
        if method not in LABELS:raise ValueError("未知方案")
        personal(raw,profile,LABELS[method],seed,dest)
        data=personal_detail(dest)
        data["folder"]="wall_lab/personal/"+dest.name
        return data
    except Rejection as exc:return dict(error=explain(raw,exc.record))
    except ValueError as exc:return dict(error=dict(message=str(exc)[:150]))

def recall(name):
    p=core.personal_folder(name,PERSONAL)
    if not p:raise ValueError("找不到个人仿真记录")
    return dict(**personal_detail(p),id=name)

def plan_requested(raw,method,profile,seed=0):
    try:
        from one_wall import recipe,calibration_for
        profile,m=resolve_default(raw,profile,LABELS[method])
        rec=recipe(profile,seed)
        role=ROLES.get(m,m)
        cal=calibration_for(m,seed,profile) if (role in ("JC","Z17","X17") and (
            (m=="JC" and profile=="unknown_mount") or (role=="Z17" and profile in ("rolling_mount",*field_study.FIXED)) or
            (role in ("Z17","X17") and profile in common_axis.FIXED))) else None
        if cal:rec["extrinsic"]=dict(rec["extrinsic"],yaw=cal["angle"])
        if profile in common_axis.FIXED:
            raw=common_axis.task(raw,role,rec["extrinsic"]["yaw"])
        scene=core.compile_task(raw)
        changes=[]
        if m in TURN:scene,changes=prepared(scene)
        corners=[]
        if m in corner_study.VARIANTS:scene,corners=corner_study.revise(scene)
        if m=="O" or m in joined.VARIANTS:scene,corners=joined.joined(scene)
        if m in ALL_APPROACH:scene,corners=arrival_plan.prepare(scene)
        wheel=[]
        if m in WHEEL_VARIANTS:scene,wheel=price_turns(scene,m)
        if profile=="d3":scene=sensed_scene(raw,scene)
        info=preview(scene)
        info["advance"]=changes
        info["corners"]=corners
        if m in WHEEL_VARIANTS:info["wheelPlan"]=wheel
        if profile in common_axis.FIXED:
            info["plannedDevice"]=raw["device_yaw_deg"]
        if m in ("J","JC","K",*SWEEPS):
            from guidance import check
            scan=rec["sensor"]
            radius=RANGES.get(m,1.7)
            info["visibility"]=check(scene,rec["extrinsic"],radius,blind=scan.get("blind_deg",0.))
            if m in SWEEPS and scan.get("dropout",0)>=.20:
                from signal_preview import preview as risk_preview
                info["stress"]=risk_preview(scene,rec["extrinsic"],dict(scan,range_m=radius))
        return dict(plan=info)
    except Rejection as ex:return dict(error=explain(raw,ex.record))

@lru_cache(maxsize=1)
def direct_cases():
    """Lookup by exact registered IDs, never by an untrusted filename."""
    import drawing_check as d
    records={}
    for j in d.jobs():
        path=d.PROTOCOL/"tasks"/(j["scene"]+".json")
        if not path.is_file():path=joined.SPEC/"tasks"/(j["scene"]+".json")
        assert path.is_file()
        for code in ("N","O","A","AXLE"):
            records[f'{j["scene"]}__D2__{j["seed"]}__{CODES[code]}']=(path,code,j["seed"])
    for j in arrival.registered():
        if j["profile"]!=arrival.FRESH or j["method"]!="X17M":continue
        path=arrival.SPEC/"tasks"/(j["scene"]+".json")
        for code in ("O","A","AXLE"):
            records[f'{j["scene"]}__D2__{j["seed"]}__{CODES[code]}']=(path,code,j["seed"])
    for j in tour.tasks():
        for code in ("N",*ADVANCED):
            records[f'{j["scene"]}__D2__{j["seed"]}__{CODES[code]}']=(tour.SPEC/"tasks"/(j["scene"]+".json"),code,j["seed"])
    assert len(records)==4970
    if (axle.SPEC/"lock.json").is_file():
        for q in axle.jobs():
            if q["profile"]!="D2" or q["stage"]!=axle.NEW:continue
            path=axle.SPEC/"tasks"/(q["scene"]+".json")
            for key,code in (("prior_tag","A"),("tag","AXLE")):
                records[q[key]]=(path,code,q["seed"])
        assert len(records)==5270
    return records

@lru_cache(maxsize=1)
def wheel_cases():
    if not (axle.SPEC/"lock.json").is_file():return {}
    records={}
    for q in axle.jobs():
        if q["profile"]!=axle.SCAN:continue
        records[q["tag"]]=dict(q["job"],method="X17W",tag=q["tag"])
        if q["stage"]==axle.NEW:records[q["prior_tag"]]=q["job"]
    assert len(records)==900
    return records

@lru_cache(maxsize=1)
def ride_cases():
    if not (ride.SPEC/"lock.json").is_file():return {}
    # Copy original clicks and sensor settings only, never inferred headings or wheel targets.
    result={}
    for q in ride.jobs():
        j=q["job"]
        for m in q["methods"]:
            suffix=j["method"] if m=="A" else j["method"][0]+"17"+m
            key=ride.name(q,m)
            assert key not in result and suffix in CODES
            result[key]=dict(j,method=suffix,tag=key)
    return result

@lru_cache(maxsize=1)
def flow_cases():
    if not (flow.SPEC/"lock.json").is_file():return {}
    from range_experiment import PLAN
    result={}
    by_job={}
    for q in flow.jobs():
        item=q["job"]
        by_job[(q["stage"],q["scene"],q["seed"])]=item
        for m in flow.arms(q):
            code=item["method"] if m=="A" else item["method"][0]+"17"+("H" if m=="P" else m)
            key=flow.label(q,m)
            assert code in CODES and key not in result
            result[key]=dict(item,method=code,tag=key)
    if PLAN.exists():
        for u in load(PLAN)["work"]:
            stage,scene,seed,m,dm=(u[k] for k in ("stage","scene","seed","method","dm"))
            item=by_job[stage,scene,seed]
            code="X"+str(dm)+m
            assert code in CODES
            key=f"{scene}__{stage}__{seed}__{m}__range{dm}"
            sensor=item["sensor"] if dm==17 else dict(item["sensor"],range_m=dm/10)
            result[key]=dict(item,method=code,tag=key,sensor=sensor)
    return result

def drawing(tag):
    """Copy only a registered drawing and its reproducible public simulation settings."""
    from one_wall import named,recipe,calibration_for
    if "__D2__" in tag:
        path,code,seed=direct_cases()[tag]
        return dict(task=load(path),method=CODES[code],profile="D2",seed=seed)
    j=flow_cases().get(tag) or ride_cases().get(tag) or wheel_cases().get(tag) or registered()[tag]
    study=j["profile"]
    if study not in (field_study.GROUP,common_axis.FRESH,corner_study.p.FRESH,corner_study.FRESH,arrival.FRESH,tour.FRESH,axle.NEW,ride.PRIMARY,flow.NEW,*joined.FAMILIES):
        raise ValueError("该试次仅支持回放")
    m,seed=j["method"],j["seed"]
    signed=j["sensor"]["drift_deg"]
    profile=("check_" if study in (field_study.GROUP,joined.WALL) else "same_")+{-3.:"m3",3.:"p3",0.:"zero"}[signed]
    cfg=recipe(profile,seed)
    cal=calibration_for(m,seed,profile)
    if cal:
        cfg["extrinsic"]=dict(cfg["extrinsic"],yaw=cal["angle"])
        if j["cal_session"]!=cal["session"]:raise ValueError("标定记录不一致")
    if RANGES.get(m,1.7)!=1.7:cfg["sensor"]["range_m"]=RANGES[m]
    if not all(j[k]==v for k,v in cfg.items()):raise ValueError("该试次无法等条件复跑")
    return dict(task=named(j["scene"]),method=CODES[m],profile=profile,seed=seed)

def compare_personal(name):
    """Permit different free-yaw plans only when the same original gates and sensor inputs are verified."""
    result=pairs(name,PERSONAL)
    first=core.personal_folder(name,PERSONAL)
    def stamp(d):
        raw=load(d/"input.json")
        record=load(d/"run.json")
        with np.load(d/"run.npz") as data:
            start=core.hashlib.sha256(data["initial"].tobytes()).hexdigest()
        return objhash([raw,record["engine_sha"],record["seed"],record["profile_id"],record["profile"],start])
    key=stamp(first)
    select=load(first/"scene.json")
    found={x["method"] for x in result["rows"]}
    for q in history(PERSONAL):
        if q["method"] in found or not any(LABELS.get(m) in TURN for m in (q["method"],result["rows"][0]["method"])):continue
        candidate=core.personal_folder(q["id"],PERSONAL)
        if not candidate:continue
        try:
            if stamp(candidate)!=key:continue
            _,item=core.pair_item(candidate)
            b=load(candidate/"scene.json")
            if load(first/"run.json")["profile_id"] in common_axis.FIXED:
                # Same raw click list, sensor, seed and physical initial state have already been checked.
                from one_wall import recipe,calibration_for
                for folder,stored in ((first,select),(candidate,b)):
                    rec=load(folder/"run.json")
                    role=LABELS[rec["method"]]
                    seed=rec["seed"]
                    profile=rec["profile_id"]
                    fit=calibration_for(role,seed,profile)
                    estimate=fit["angle"] if fit else recipe(profile,seed)["extrinsic"]["yaw"]
                    expected=common_study.prepare(load(folder/"input.json"),ROLES.get(role,role),estimate)[1]
                    if role in corner_study.VARIANTS:expected,_=corner_study.revise(expected)
                    if role in joined.VARIANTS:expected,_=joined.joined(expected)
                    if role in ALL_APPROACH:expected,_=arrival_plan.prepare(expected)
                    if role in WHEEL_VARIANTS:expected,_=price_turns(expected,role)
                    if objhash(expected)!=objhash(stored):raise ValueError("同机任务与记录不符")
            elif any(LABELS.get(m) in ("O",*ADVANCED,*corner_study.VARIANTS,*joined.VARIANTS) for m in (q["method"],result["rows"][0]["method"])):
                for folder,stored in ((first,select),(candidate,b)):
                    code=LABELS[load(folder/"run.json")["method"]]
                    expected=core.compile_task(load(folder/"input.json"))
                    if code in TURN:expected,_=prepared(expected)
                    if code in corner_study.VARIANTS:expected,_=corner_study.revise(expected)
                    if code=="O" or code in joined.VARIANTS:expected,_=joined.joined(expected)
                    if code in ADVANCED:expected,_=arrival_plan.prepare(expected)
                    if code in WHEEL_VARIANTS:expected,_=price_turns(expected,code)
                    if objhash(expected)!=objhash(stored):raise ValueError("拐点姿态与记录不符")
            elif LABELS.get(q["method"]) in TURN:invariants(select,b)
            else:invariants(b,select)
        except (ValueError,AssertionError,KeyError,OSError):continue
        result["rows"].append(item)
        found.add(q["method"])
    result["key"]=key
    return result

class Desk(core.Local):
    def do_POST(self):
        if self.path!="/api/wall-plan":return super().do_POST()
        if not self.local(True):return self.fail("需要本机仿真令牌",403)
        try:
            n=int(self.headers.get("Content-Length","-1"))
            if n<2 or n>core.MAX_LEN:return self.fail("输入大小不合适",413)
            data=core.json.loads(self.rfile.read(n))
            method,profile=data["method"],data["profile"]
            if method not in core.METHODS or profile not in core.profiles():return self.fail("未知的仿真选项")
            seed=data.get("seed",0)
            if type(seed) is not int or not 0<=seed<2**31:return self.fail("种子超出范围")
            # The parent remains read-only while the compiler is in the single-process local simulation pool.
            with core.MUTEX:
                if any(not x.done() for x in core.STATE.values()):return self.fail("请等待当前仿真结束",409)
                future=self.server.pool.submit(plan_requested,data["task"],method,profile,seed)
            return self.send_body(core.encode(future.result()))
        except (ValueError,TypeError,KeyError,IndexError,AttributeError,OverflowError,RecursionError,AssertionError) as exc:
            return self.fail("请检查任务输入。"+str(exc)[:140])
    def video(self,file):
        size=file.stat().st_size
        r=re.fullmatch(r"bytes=(\d+)-(\d*)",self.headers.get("Range",""))
        start=int(r[1]) if r else 0
        stop=min(int(r[2])+1,size) if r and r[2] else size
        if start>=stop:return self.fail("range",416)
        self.send_response(206 if r else 200)
        self.send_header("Content-Type","video/mp4")
        self.send_header("Accept-Ranges","bytes")
        if r:self.send_header("Content-Range",f"bytes {start}-{stop-1}/{size}")
        self.send_header("Content-Length",str(stop-start))
        self.end_headers()
        with file.open("rb") as stream:
            stream.seek(start)
            try:
                while stream.tell()<stop:self.wfile.write(stream.read(min(262144,stop-stream.tell())))
            except (BrokenPipeError,ConnectionResetError):pass

    def do_GET(self):
        if not self.local():return self.fail("Local host only",403)
        key=urlsplit(self.path).path
        if key=="/api/info":
            return self.send_body(core.encode(dict(token=core.TOKEN,methods=core.METHODS,
                        profiles=list(core.profiles()),engine="MuJoCo",version=5,lab="wall")))
        if key=="/favicon.ico":return self.send_body(b"","image/x-icon",204)
        if key in ("/web/canvas.js","/web/orbit.js"):
            # Keep the original editor files untouched. Separate the requested body reference from
            # the physical device axis, and never write either result back to the raw drawing.
            script=(Y/key.lstrip("/")).read_text()
            if "fr.yaw+raw.device_yaw_deg" not in script:return self.fail("设备轴接口变化",409)
            script=script.replace("fr.yaw+raw.device_yaw_deg","fr.yaw+(replay?.physicalDevice??plan?.plannedDevice??raw.device_yaw_deg)")
            script=script.replace(":raw.device_yaw_deg",":(plan?.plannedDevice??raw.device_yaw_deg)")
            return self.send_body(script.encode(),"text/javascript; charset=utf-8")
        if key in ("/","/index.html"):
            html=(Y/"index.html").read_text()
            if core.METHODS==("WALL-OMNI",):
                html=html.replace('<html lang="zh-CN">','<html lang="zh-CN" data-omni="1">')
            html=html.replace("WingModeRL V5 · 运动工作台","WingModeRL V5 · 路径与朝向")
            html=html.replace('<script defer src="web/canvas.js">','<script defer src="/wall_lab/editor.js"></script><script defer src="web/canvas.js">')
            html=html.replace('<a href="report.html">研究报告</a>','<a href="/wall_lab/index.html">定位与航向</a>')
            return self.send_body(html.encode(),"text/html; charset=utf-8")
        if key.startswith(("/api/trial/","/api/scan/","/api/drawing/")):
            tag=unquote(key.split("/")[-1])
            catalog=direct_cases() if key.startswith("/api/drawing/") and "__D2__" in tag else registered()
            if tag not in catalog:
                from replay_motion import registry
                copy=key.startswith("/api/drawing/") and (tag in wheel_cases() or tag in ride_cases() or tag in flow_cases())
                saved=key.startswith("/api/trial/") and tag in registry()
                if not copy and not saved:return self.fail("未登记的仿真",404)
            try:
                if key.startswith("/api/drawing/"):return self.send_body(core.encode(drawing(tag)))
                if key.startswith("/api/scan/"):return self.send_body(packed(tag).encode(),"text/plain; charset=us-ascii")
                return self.send_body(core.encode(detail(VIRTUAL/tag)))
            except (KeyError,ValueError,OSError,AssertionError):return self.fail("记录校验失败或仿真未完成",409)
        if key.startswith("/wall_lab/"):
            rel=key[len("/wall_lab/"):] or "index.html"
            q=W/rel
            ok=(q.is_relative_to(W) and q.resolve()==q and q.is_file() and (
                rel in ("frozen/groups.csv","frozen/paired.csv","frozen/trials.csv","frozen/changed.csv","frozen/failures.csv","arrival_direct/spec/clearance.csv","index.html","theme.css","monitor.js","selector.js","motion.js","motion_data.js","editor.js","catalog.js","README.md") or
                (q.parent==W/"bundle" and q.suffix==".js") or (q.parent in (W/"evidence",W/"evidence"/"library") and q.suffix in (".csv",".json"))
                or (q.parent in (W/"wheel_check"/"evidence",W/"wheel_check"/"delay"/"evidence",W/"ride_check"/"evidence",W/"flow_check"/"evidence",W/"flow_check"/"delay"/"evidence",W/"scan_range"/"evidence",W/"evidence"/"steering",W/"evidence"/"steering"/"servo",W/"wheel_check"/"development"/"post_claim",W/"mode_check"/"evidence",W/"support_range"/"evidence",W/"evidence"/"margin",W/"evidence"/"direct",W/"evidence"/"support",W/"tour_check"/"direct",W/"tour_check"/"evidence",W/"surface_trial"/"evidence",W/"mount_trial"/"evidence",W/"approach_trial"/"evidence",W/"sweep_trial"/"evidence",W/"reach_trial"/"evidence",W/"auto_trial"/"evidence",W/"calibrated_trial"/"evidence",W/"same_lidar"/"evidence",W/"range_check"/"evidence",W/"phase_check"/"evidence",W/"corner_check"/"evidence",W/"station_check"/"evidence",W/"joined_check"/"evidence",W/"drawing_check"/"evidence",W/"arrival_check"/"evidence",W/"arrival_direct"/"evidence",W/"integrity_trial"/"evidence",W/"travel_trial"/"evidence",W/"lost_signal"/"evidence",W/"rolling_mount"/"evidence",W/"qualification"/"evidence",W/"evidence"/"progress") and q.suffix==".csv")
                or (q.parent==W/"movies" and q.suffix==".mp4") or (q.parent==W/"plots" and q.suffix==".png")))
            if not ok:return self.fail("not found",404)
            if q.suffix==".mp4":return self.video(q)
            mime=mimetypes.guess_type(q.name)[0] or "application/octet-stream"
            return self.send_body(q.read_bytes(),mime+("; charset=utf-8" if mime.startswith("text/") else ""))
        super().do_GET()

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port",type=int,default=8767)
    p.add_argument("--open",action="store_true")
    p.add_argument("--studio",action="store_true",help="打开手绘界面")
    p.add_argument("--archive",action="store_true",help="显式开启历史研究对照。默认仅运行冻结版 V5-OMNI。")
    a=p.parse_args()
    print("Verified",verify(),calibration.verify(),interruption.verify(),joined.verify(),arrival.verify(),tour.verify())
    core.METHODS=tuple(v for k,v in CODES.items() if k!="OMNI") if a.archive else ("WALL-OMNI",)
    core.profiles=profiles if a.archive else lambda: OMNI_PROFILES
    core.simulate=simulate
    core.recall=recall
    core.history=lambda base=PERSONAL:history(base)
    core.paired=compare_personal
    with ThreadingHTTPServer(("127.0.0.1",a.port),Desk) as server:
        with ProcessPoolExecutor(max_workers=1,mp_context=get_context("spawn")) as pool:
            server.pool=pool
            target="?case=P1&studio=1" if a.studio or not a.archive else "wall_lab/index.html?case=shared"
            url=f"http://127.0.0.1:{server.server_port}/"+target
            print("WingModeRL V5 · 墙面校正，仅仿真。Ctrl+C 关闭。",url)
            if a.open:
                try:subprocess.Popen(["/mnt/c/Windows/explorer.exe",url])
                except OSError:print("请手动访问",url)
            try:server.serve_forever()
            except KeyboardInterrupt:pass
