"""Optional loopback front end. Reuses the installed V5 editor without overwriting its files."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from http.server import ThreadingHTTPServer
from multiprocessing import get_context
from urllib.parse import urlsplit
import mimetypes
import subprocess
import numpy as np
from common import load,sha
from metrics import fields
from registry import LAB,REG,validate
from study import read_data,physical
from v5_task import Y, Rejection
from v5_advice import explain
import v5_server as core
import v5_view
from one import personal,calibration_record,PERSONAL,POLICIES,lab_profiles
from supplement import P as SYNC_SPEC, RAW,lookup,verify as sync_verify
from wing_mj.v3.route import wrap

ORIGINAL=v5_view.unpack
HISTORY=core.history
PAIRS=core.paired
LABELS={v:k for k,v in POLICIES.items()}
LABELS["Fwarm"]="YAW-Fwarm"

@lru_cache(maxsize=1)
def registered():
    main={j["tag"]:(j,False) for j in load(REG/"schedule.json")}
    for j in load(SYNC_SPEC/"jobs.json"):
        assert j["tag"] not in main
        main[j["tag"]]=j,True
    return main

def unpack(path):
    # The synthetic path below is just the lookup key for the sealed experiment.
    if path.parent!=LAB/"registered":return ORIGINAL(path)
    j,extra=registered()[path.name]
    if extra:
        p=RAW/j["stage"]/j["tag"]
        rec=load(p.with_suffix(".json"))
        assert rec["job"]==j and rec["registration"]==sha(SYNC_SPEC/"lock.json")
        assert rec["evidence"]==sha(p.with_suffix(".npz"))
        with np.load(p.with_suffix(".npz")) as f:t=dict(f)
        assert physical(t)==rec["state_sha"]
    else:rec,t=read_data(j,sha(REG/"lock.json"))
    row=dict(rec.get("row",rec["stats"]),method=LABELS[j["method"]],profile_id=j["profile"],
             profile=j["config"],trace_sha=rec.get("evidence") or rec["ref"])
    return lookup(j["scene"]),row,rec["stats"],t

def detail(path):
    r=v5_view.replay(path)
    sc,row,metrics,t=unpack(path)
    frame=t.get("yaw_log")
    if frame is not None:
        yaw=t["trace"][:,4]
        raw=np.degrees(wrap(frame[1:,1]-yaw))
        used=np.degrees(wrap(frame[1:,2]-yaw))
        r["alignment"]=dict(observer=row["observer"],
            values=np.column_stack([raw,frame[1:,3],used,frame[1:,11],frame[1:,6]]).round(5).tolist())
    if row.get("method")=="YAW-Fwarm":
        if path.parent==LAB/"registered":
            job,_=registered()[path.name]
            cal=LAB/"runs"/"calibration"/(job["cal"]+".json")
            r["calSeconds"]=load(cal)["stats"]["elapsed_s"]
        else:
            cal=path.parent.with_name(path.parent.name+"-cal")/"metrics.json"
            if cal.is_file():r["calSeconds"]=load(cal)["elapsed_s"]
    if not metrics["ok"]:
        f=fields(t)
        initial=np.array(sc["raw_xy"][0])
        shift=np.hypot(f["x"]-initial[0],f["y"]-initial[1])
        messages=[]
        if metrics["guard_block_s"]>.9*metrics["elapsed_s"] and max(shift)<.05:
            messages.append("起点附近长时间受保护拦截。请检查放车位置和车身方向，原线未改动。")
        if metrics.get("abort_reason")=="stale_pose":
            messages.append("定位过期，已请求停止。最大观测年龄 %.0f ms。"%metrics["age_max_ms"])
        if frame is not None:
            obs=row["observer"]
            early=any(a.get("peak_s",1.e10)<(obs["first_s"] or 0.) and a.get("peak_deg",0)>a.get("tolerance_deg",3.) for a in metrics["angles"])
            if early and not obs["prior_deg"]:
                messages.append("首次有效校正前已出现姿态越界，可比较独立标定。")
        if metrics.get("timeout") and not messages:
            messages.append("未在时限内完成。末 5 秒连续停稳计数最高 %d 拍。"%max(f["dwell"][-250:]))
        if messages:r["diagnosis"]=" ".join(messages)
    if path.parent==LAB/"registered":
        j,_=registered()[path.name]
        r["sealed"]=dict(stage=j["stage"],profile=j["profile"],stim=j.get("stim"))
    return dict(plan=v5_view.compact(sc),task=sc["input"],replay=r)

def simulate(raw,method,profile,seed,path):
    dest=PERSONAL/path.name
    if method not in LABELS.values():raise ValueError("Unknown adapter")
    variant=POLICIES.get(method,"Fwarm")
    try:
        prior=None
        if variant=="Fwarm":
            # Local what-if. The sensor offset in the original disturbance model depends on the seed.
            # Re-run the same simulated sensor on an independent 2.4 m calibration route.
            folder=dest.with_name(dest.name+"-cal")
            _,m=personal(lookup("CalLine")["input"],profile,"C",seed,folder)
            calibration_record(folder)
            prior=folder/"calibration.json"
        personal(raw,profile,variant,seed,dest,calibration=prior)
        data=detail(dest/"run")
        data["folder"]="yaw_lab/personal/"+dest.name
        return data
    except Rejection as exc:return dict(error=explain(raw,exc.record))
    except ValueError as exc:return dict(error=dict(message=str(exc)[:150]))

def recall(name):
    p=core.personal_folder(name,PERSONAL)
    if not p:raise ValueError("找不到航向实验记录")
    return dict(**detail(p/"run"),id=name)

class Desk(core.Local):
    def do_GET(self):
        if not self.local():return self.fail("Local host only",403)
        key=urlsplit(self.path).path
        if key=="/api/info":
            return self.send_body(core.encode(dict(token=core.TOKEN,methods=core.METHODS,
                profiles=list(lab_profiles()),engine="MuJoCo",version=5)))
        if key=="/favicon.ico":return self.send_body(b"","image/x-icon",204)
        if key in ("/","/index.html"):
            html=(Y/"index.html").read_text()
            html=html.replace("WingModeRL V5 · 运动工作台","WingModeRL V5 · 航向实验")
            html=html.replace('<script defer src="web/canvas.js">','<script defer src="/yaw_lab/desk.js"></script><script defer src="web/canvas.js">')
            html=html.replace('<a href="report.html">研究报告</a>','<a href="/yaw_lab/analysis.html">航向对照</a>')
            return self.send_body(html.encode(),"text/html; charset=utf-8")
        if key.startswith("/api/trial/"):
            tag=key.split("/")[-1]
            if tag not in registered():return self.fail("未登记的仿真",404)
            try:return self.send_body(core.encode(detail(LAB/"registered"/tag)))
            except (KeyError,ValueError,OSError,AssertionError):return self.fail("原始记录未生成或校验失败",409)
        if key.startswith("/yaw_lab/"):
            rel=key[len("/yaw_lab/"):]
            path=LAB/rel
            if not (path.is_file() and path.resolve()==path and path.is_relative_to(LAB) and
                    (rel in ("desk.js","analysis.html","analysis.js","library.js","style.css","summary.js","README.md")
                    or (path.parent==LAB/"replay" and path.suffix==".js")
                    or (path.parent==LAB/"evidence" and path.suffix in (".csv",".json"))
                    or (path.parent==LAB/"plots" and path.suffix==".png"))):
                return self.fail("not found",404)
            mime=mimetypes.guess_type(path.name)[0] or "application/octet-stream"
            return self.send_body(path.read_bytes(),mime+("; charset=utf-8" if mime.startswith("text/") else ""))
        return super().do_GET()

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port",type=int,default=8766)
    p.add_argument("--open",action="store_true")
    a=p.parse_args()
    print("Verified",validate(),sync_verify())
    # Bind only this new process. The baseline service on 8765 is independent.
    v5_view.unpack=unpack
    core.METHODS=tuple(LABELS.values())
    core.profiles=lab_profiles
    core.simulate=simulate
    core.recall=recall
    core.history=lambda base=PERSONAL:HISTORY(base)
    core.paired=lambda name:PAIRS(name,PERSONAL)
    with ThreadingHTTPServer(("127.0.0.1",a.port),Desk) as server:
        with ProcessPoolExecutor(max_workers=1,mp_context=get_context("spawn")) as pool:
            server.pool=pool
            url=f"http://127.0.0.1:{server.server_port}/yaw_lab/analysis.html"
            print("V5 · 航向实验，仅仿真。Ctrl+C 关闭。",url)
            if a.open:
                try:subprocess.Popen(["/mnt/c/Windows/explorer.exe",url])
                except OSError:print("请手动访问",url)
            try:server.serve_forever()
            except KeyboardInterrupt:pass
