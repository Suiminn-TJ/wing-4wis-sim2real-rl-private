"""127.0.0.1 local simulator. No arbitrary commands, paths, device or ROS access."""
import argparse, json, mimetypes, secrets, threading, subprocess, traceback
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import urlsplit,unquote
from datetime import datetime
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from v5_task import Y, METHODS, Rejection, from_csv
from v5_plan import compile_task
from v5_one import profiles
from v5_view import compact, replay,build
from common import plain, load, sha, objhash
import numpy as np
import hashlib
from v5_prepare import verify
from v5_advice import explain
from v5_batch import jobs
import re

MUTEX=threading.Lock()
TOKEN=secrets.token_hex(24)
STATE={}
MAX_LEN=512*1024


def simulate(raw,method,profile,seed,dest):
    from v5_one import run
    try:
        sc,m=run(raw,profile,method,seed,dest)
        return dict(plan=compact(sc),replay=replay(dest/"run"),folder=str(dest.relative_to(Y)))
    except Rejection as exc:return dict(error=explain(raw,exc.record))


def do_plan(raw):
    try:return dict(plan=compact(compile_task(raw)))
    except Rejection as ex:return dict(error=explain(raw,ex.record))


@lru_cache(maxsize=1)
def index():
    return {j["tag"]:j for j in jobs()}


@lru_cache(maxsize=1)
def probes():
    import itertools
    from v5_faults import CASES,FAULTS,CONDITIONS,SEEDS
    return {"__".join(map(str,q)) for q in itertools.product(CASES,FAULTS,SEEDS,CONDITIONS)}


def encode(data):
    return json.dumps(data,ensure_ascii=False,separators=(",",":"),default=plain,allow_nan=False).encode()


# Only completed local simulator outputs can be opened. Never accept a path from the UI.
HISTORY_NAME=re.compile(r"[0-9]{8}-[0-9]{6}-(?:[0-9a-f]{8}|[0-9]{6}_[A-Za-z0-9-]+)")
RUN_FILES=("input.json","scene.json","metrics.json","run.json","run.npz")


def personal_folder(name,base=Y/"personal"):
    if not isinstance(name,str) or not HISTORY_NAME.fullmatch(name):return
    f=base/name
    if f.resolve()!=f or not f.is_dir():return
    if all((f/k).is_file() and (f/k).resolve()==f/k for k in RUN_FILES):return f


def history(base=Y/"personal"):
    if not base.is_dir():return []
    rows=[]
    for d in sorted(base.iterdir(),reverse=True):
        p=personal_folder(d.name,base)
        if not p:continue
        try:
            m=load(p/"metrics.json")
            raw=load(p/"input.json")
            rows.append(dict(id=d.name,method=m["method"],label=str(raw.get("label",raw.get("id","自绘路径")))[:54],
                  points=len(raw["path"]),ok=m["ok"],profile=load(p/"run.json")["profile_id"],seed=m["seed"],elapsed=m["elapsed_s"]))
        except (OSError,ValueError,KeyError,TypeError):continue
        if len(rows)==20:break
    return rows


def recall(name,base=Y/"personal"):
    p=personal_folder(name,base)
    if not p:raise ValueError("没有找到完整的个人仿真记录。")
    sc=load(p/"scene.json")
    return dict(task=load(p/"input.json"),plan=compact(sc),replay=replay(p/"run"),id=name)


def pair_item(p):
    """Require identical inputs and the actual simulated start state, not just a matching label."""
    rec=load(p/"run.json")
    m=load(p/"metrics.json")
    if (rec["tag"]!=p.name or rec["method"]!=m["method"] or rec["seed"]!=m["seed"]
        or rec["trace_sha"]!=sha(p/"run.npz")):
        raise ValueError("个人仿真记录与原始数据不一致。")
    with np.load(p/"run.npz") as t:
        start=hashlib.sha256(t["initial"].tobytes()).hexdigest()
    key=objhash([rec["engine_sha"],load(p/"input.json"),load(p/"scene.json"),
                 rec["profile_id"],rec["profile"],m["seed"],start])
    def mm(field):
        return None if m.get(field) is None else 1000*m[field]
    fields=("method","seed","ok","failure","released","arrow_count","arrows_passed","switches")
    item=dict(tag=p.name,personal=True,profile=rec["profile_id"],time=m["elapsed_s"],
              rms=mm("dense_rms_m"),gap=mm("min_clearance_m"),slip=mm("slip_mean_m_s"),
              angle=max((v["peak_deg"] for v in m["angles"] if "peak_deg" in v),default=None),
              still=m["no_motion_s"],jerk=m["jerk_rms_m_s3"],trace_sha=rec["trace_sha"],
              **{f:m[f] for f in fields})
    return key,item


def paired(name,base=Y/"personal"):
    first=personal_folder(name,base)
    if not first:raise ValueError("记录未找到。")
    try:key,row=pair_item(first)
    except (KeyError,ValueError,OSError) as exc:raise ValueError("该记录缺少完整配对依据，请重新运行。") from exc
    group={row["method"]:row}
    for r in history(base):
        if r["method"] in group or r["seed"]!=row["seed"] or r["profile"]!=row["profile"]:continue
        p=personal_folder(r["id"],base)
        if not p:continue
        try:k,b=pair_item(p)
        except (KeyError,ValueError,TypeError,OSError):continue
        if k==key:group[b["method"]]=b
    return dict(rows=list(group.values()),key=key)


class Local(BaseHTTPRequestHandler):
    def local(self,post=False):
        allowed=("127.0.0.1:"+str(self.server.server_port),"localhost:"+str(self.server.server_port))
        host=self.headers.get("Host","")
        return host in allowed and (not post or (self.headers.get("Origin")=="http://"+host and
             secrets.compare_digest(self.headers.get("X-Wing",""),TOKEN)))

    def send_body(self,content,t="application/json; charset=utf-8",code=200):
        self.send_response(code)
        self.send_header("Content-Type",t)
        self.send_header("X-Content-Type-Options","nosniff")
        self.send_header("X-Frame-Options","DENY")
        self.send_header("Referrer-Policy","no-referrer")
        self.send_header("Cache-Control","no-store")
        self.send_header("Content-Length",str(len(content)))
        self.end_headers()
        try:self.wfile.write(content)
        except (BrokenPipeError,ConnectionResetError):pass

    def fail(self,msg,code=400):
        self.send_body(encode(dict(error=dict(message=msg))),code=code)

    def do_GET(self):
        if not self.local():return self.fail("Local host only",403)
        url=urlsplit(self.path)
        key=unquote(url.path)
        if key=="/api/info":
            return self.send_body(encode(dict(token=TOKEN,methods=METHODS,profiles=list(load(Y/"protocol/profiles.json")),engine="MuJoCo",version=5)))
        if key.startswith("/api/status/"):
            task=key.split("/")[-1]
            with MUTEX:
                job=STATE.get(task)
                if not job:return self.fail("该任务不在当前服务器会话",404)
                if not job.done():return self.send_body(encode(dict(running=True)))
            try:return self.send_body(encode(job.result()))
            except Exception as exc:
                traceback.print_exc()
                return self.fail("仿真异常，结果未计入通过。"+str(exc)[:120],500)
        if key.startswith("/api/replay/"):
            tag=key.split("/")[-1]
            if tag in probes():
                f=Y/"diagnostic"/"records"/tag
                if not f.with_suffix(".json").is_file():return self.fail("中断诊断没有完成",404)
                try:
                    r=replay(f)
                    group="sensed" if r["baseline"]=="D3" else "scenes"
                    sc=load(Y/"protocol"/group/(r["scene"]+".json"))
                    return self.send_body(encode(dict(replay=r,plan=compact(sc))))
                except Exception as ex:return self.fail(str(ex),409)
            j=index().get(tag)
            if not j:return self.fail("未登记的试次",404)
            f=Y/"results"/j["stage"]/tag
            if not f.with_suffix(".json").is_file():return self.fail("试次尚未完成",404)
            try:
                return self.send_body(encode(dict(replay=replay(f),plan=compact(load(Y/"protocol"/j["source"])))))
            except Exception as ex:return self.fail(str(ex),409)
        if key=="/":key="/index.html"
        path=(Y/key.lstrip("/")).resolve()
        pub=path.is_relative_to(Y) and path.is_file() and (
            path.parent==Y and path.name in ("index.html","README.md","analysis.html","report.html","V5_实验报告.md","V5_实验报告.pdf") or
            path.relative_to(Y).as_posix() in ("protocol/draws.csv","protocol/profiles.json",
                      "audit/negative_witnesses.csv","diagnostic/moving_loss.csv","watchdog/all.csv","audit/device/calibration.csv") or
            path.relative_to(Y).parts[0] in ("web","figures","videos","tables","docs","examples")
        ) and path.suffix.lower() in (".md",".html",".js",".css",".svg",".json",".csv",".pdf",".mp4",".png",".webp")
        if not pub:return self.fail("not found",404)
        mime=mimetypes.guess_type(str(path))[0] or "application/octet-stream"
        # Browser video seeks use single byte ranges.
        if path.suffix==".mp4":
            size=path.stat().st_size
            r=re.fullmatch(r"bytes=(\d+)-(\d*)",self.headers.get("Range",""))
            start=int(r[1]) if r else 0
            stop=min(int(r[2])+1,size) if r and r[2] else size
            if start>=stop:return self.fail("range",416)
            self.send_response(206 if r else 200)
            self.send_header("Content-Type",mime)
            self.send_header("Accept-Ranges","bytes")
            if r:self.send_header("Content-Range",f"bytes {start}-{stop-1}/{size}")
            self.send_header("Content-Length",str(stop-start))
            self.end_headers()
            with path.open("rb") as f:
                f.seek(start)
                try:
                    while f.tell()<stop:self.wfile.write(f.read(min(262144,stop-f.tell())))
                except (BrokenPipeError,ConnectionResetError):pass
            return
        if mime.startswith("text/"):mime+="; charset=utf-8"
        return self.send_body(path.read_bytes(),mime)

    def do_POST(self):
        if not self.local(True):return self.fail("当前页面未获本机仿真令牌，请刷新",403)
        try:
            n=int(self.headers.get("Content-Length","-1"))
            if n<2 or n>MAX_LEN:return self.fail("输入大小不合适",413)
            data=json.loads(self.rfile.read(n))
            if self.path=="/api/history":return self.send_body(encode(dict(rows=history())))
            if self.path=="/api/paired":return self.send_body(encode(paired(data["id"])))
            if self.path=="/api/recall":return self.send_body(encode(recall(data["id"])))
            raw=data["task"]
            if self.path=="/api/plan":
                value=do_plan(raw)
            elif self.path=="/api/run":
                policy=data["method"]
                seed=data["seed"]
                profile=data["profile"]
                if policy not in METHODS or type(seed) is not int or not 0<=seed<2**31 or profile not in profiles():
                    return self.fail("未知策略、扰动或初态")
                with MUTEX:
                    for prev in list(STATE)[:-3]:
                        if STATE[prev].done():del STATE[prev]
                    if any(not f.done() for f in STATE.values()):return self.fail("当前已有仿真运行，请稍后再试",409)
                    name=datetime.now().strftime("%Y%m%d-%H%M%S-")+secrets.token_hex(4)
                    dest=Y/"personal"/name
                    STATE[name]=self.server.pool.submit(simulate,raw,policy,profile,seed,dest)
                    value=dict(ticket=name)
            elif self.path=="/api/csv":
                value=dict(task=from_csv(data["csv"],raw["map"],raw.get("start_yaw_deg",0.)))
            else:return self.fail("not found",404)
            self.send_body(encode(value))
        except (ValueError,TypeError,IndexError,KeyError,OverflowError,AssertionError,AttributeError,RecursionError) as exc:
            self.fail("请检查任务输入。"+str(exc)[:140])


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--port",type=int,default=8765)
    p.add_argument("--open",action="store_true")
    p.add_argument("--rebuild-catalog",action="store_true")
    args=p.parse_args()
    print("Checking frozen evaluator",verify())
    if args.rebuild_catalog or not (Y/"web"/"catalog.js").exists():build()
    with ThreadingHTTPServer(("127.0.0.1",args.port),Local) as server:
        with ProcessPoolExecutor(max_workers=1,mp_context=get_context("spawn")) as pool:
            server.pool=pool
            url=f"http://127.0.0.1:{server.server_port}/"
            print("WingModeRL V5 · 仅仿真 · Ctrl+C 关闭",url)
            if args.open:
                try:subprocess.Popen(["/mnt/c/Windows/explorer.exe",url])
                except OSError:print("未能自动打开浏览器，请访问",url)
            try:server.serve_forever()
            except KeyboardInterrupt:pass
