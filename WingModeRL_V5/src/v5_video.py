"""Render only archived qpos/qvel. No interpolation, new dynamics, or real-world control."""
import os
os.environ.setdefault("LP_NUM_THREADS","2")
import argparse,math,subprocess,time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import xml.etree.ElementTree as ET
from functools import lru_cache
from PIL import Image,ImageDraw
import numpy as np
import camera
from metrics import fields
from video import label,card,badge,INK,SLATE,RED,LIGHT,BASE,ACCENT,GOLD
from common import load,write,sha,table
from v5_view import replay,unpack,result_file,STAGES
from v5_task import Y
from v5_archive import HISTORICAL,legacy_trace
from wing_mj.v3.route import wrap

SIZE=(1920,1080)
NAVY="#102837"
BLUE="#2466CC"
ORANGE="#C97401"
MINT="#38DEBD"
WHITE="#FFFFFF"
MODES={1:"CRUISE",2:"CRAB",5:"OMNI",3:"SPIN",4:"HOLD",0:"–"}
MC={1:"#7354BF",2:"#24919F",3:"#AE5D32",5:"#087D69",4:"#627A8E"}
REASONS={"success":"通过","interval_yaw":"姿态区超差","signed_spin":"转向未通过","timeout":"超时",
         "fixed_yaw":"固定朝向超差","stale_pose":"定位超龄","scan_unavailable":"扫描缺失",
         "ordered_gates":"漏过门点","sequence":"次序错误","turn":"旋转未达标","protect":"保护中止"}

# V4's official display mesh. A white spoke is attached directly to each spinning wheel.
base_visual=camera.visual
def visual(sc):
    root=ET.fromstring(base_visual(sc))
    for w in ["fl","fr","rl","rr"]:
        b=root.find(".//body[@name='"+w+"_wheel']")
        for sign in (-1,1):
            camera.geom(b,type="box",pos="0 %.5f .025"%(sign*.0206),size=".004 .0005 .022",rgba=".88 .96 1 1")
            camera.geom(b,type="cylinder",pos="0 %.5f 0"%(sign*.021),size=".014 .001",
                        euler="1.5707963 0 0",rgba=".51 .68 .75 1")
    for geom in root.findall(".//worldbody/geom"):
        name=geom.get("name","")
        if name.startswith("wall_") and int(name.split("_")[1])>=len(sc["world"]["walls"]):
            geom.set("rgba",".76 .31 .15 .45")
    return ET.tostring(root,encoding="unicode")


def arrow(draw,a,b,fill,width=4,cap=10):
    x,y=b
    phi=math.atan2(y-a[1],x-a[0])
    draw.line([a,b],fill,width)
    draw.polygon([b,*[(x-cap*math.cos(phi+r),y-cap*math.sin(phi+r)) for r in (-.54,.54)]],fill)

def dot(d,p,r,color):
    x,y=p
    d.ellipse((x-r,y-r,x+r,y+r),fill=color)

class Floor:
    """Map panel renders obstacle heights in plan view and the physical 500 x 400 mm hull."""
    def __init__(self,sc,points,w,h):
        z=2
        self.w=w
        self.h=h
        self.xy=np.asarray(sc["raw_xy"],dtype=float)
        self.track=points
        self.im=Image.new("RGB",(w*z,h*z),"#F0F5F7")
        d=ImageDraw.Draw(self.im)
        world=sc["world"]
        rr=np.array(world["free_rects"])
        x0,y0=rr[:,:2].min(0)
        x1,y1=rr[:,2:].max(0)
        k=min((w-44)/(x1-x0),(h-40)/(y1-y0))*z
        def screen(p):return (round(z*w/2+k*(p[0]-(x0+x1)/2)),round(z*h/2-k*(p[1]-(y0+y1)/2)))
        self.at=screen
        self.k=k
        def rect(r,fill,outline=None,width=1):
            x,b=screen(r[:2])
            u,a=screen(r[2:])
            d.rectangle((x,a,u,b),fill=fill,outline=outline,width=width)
        for r in rr:rect(r,WHITE,"#7F9BAB",4*z)
        for r in rr:rect(r,WHITE)
        # Draw the actual boundary wall rectangles so unions have no internal seam.
        for obj in world["walls"]:rect(obj["rect"],"#AFC1C9")
        for obj in world["objects"]:rect(obj["rect"],"#EAB69F","#BF7352",z*2)
        d.line([screen(p) for p in self.xy],fill="#91A7B4",width=z*5,joint="curve")
        for a in sc["arrows"]:
            j=a["segment"]
            start=self.xy[j]
            v=self.xy[j+1]-start
            v/=np.linalg.norm(v)
            ticks=np.linspace(a["start"],a["end"],max(3,int((a["end"]-a["start"])*k/(52*z))+1))
            ang=np.linspace(a["yaw0"],a["yaw1"],len(ticks))
            path=[screen(start+v*r) for r in ticks]
            d.line(path,fill=GOLD,width=z*10)
            for pt,o in zip(path,ang):
                end=(pt[0]+math.cos(o)*21*z,pt[1]-math.sin(o)*21*z)
                arrow(d,pt,end,ORANGE,2*z,7*z)
        for p in self.xy:dot(d,screen(p),6*z,INK)
        self.line=[screen(p) for p in points]
        self.runs=[0]
        bar=1 if k<175*z else .5
        d.line([(22*z,h*z-16*z),((22+bar*k/z)*z,h*z-16*z)],SLATE,3*z)
        label(d,((28+bar*k/z)*z,h*z-16*z),f"{bar:g} m",16*z,SLATE,"m")
    def frame(self,i,pose,ref):
        im=self.im.copy()
        d=ImageDraw.Draw(im)
        x,y,a=pose
        p=self.at((x,y))
        if i>0:d.line(self.line[:i+1],BLUE,6,joint="curve")
        q=np.array([[.25,-.2],[.25,.2],[-.25,.2],[-.25,-.2]])
        c=math.cos(a)
        s=math.sin(a)
        d.polygon([self.at(v) for v in q@np.array([[c,s],[-s,c]])+np.array([x,y])],fill=INK,outline=WHITE,width=2)
        r=max(60,self.k*.34)
        for length,angle,color,width in [(r+18,ref,ORANGE,10),(r,a,"#05BCA2",7)]:
            arrow(d,p,(p[0]+math.cos(angle)*length,p[1]-math.sin(angle)*length),color,width,18)
        return im.resize((self.w,self.h),Image.Resampling.LANCZOS)


def textstat(d,x,y,title,value,accent=INK,unit="",size=30):
    label(d,(x,y),title,21,SLATE)
    label(d,(x,y+43),value,size,accent,"m")
    if unit:label(d,(x+len(value)*size*.55+6,y+43),unit,18,SLATE,"n")

class Panel:
    def __init__(self,path,dual):
        self.path=Path(path)
        if self.path.name==HISTORICAL:
            self.sc,self.run,self.m,self.a,self.data=legacy_trace()
        else:
            self.sc,self.run,self.m,self.a=unpack(self.path)
            self.data=replay(self.path)
        self.rows=np.array(self.data["series"])
        self.t=self.rows[:,0]
        self.end=self.t[-1]
        self.dual=dual
        self.f=fields(self.a)
        self.name="Omni 归档" if self.path.name==HISTORICAL else self.run["method"]
        self.target=np.unwrap(self.rows[:,4])
        self.heading=np.unwrap(self.rows[:,3])
        self.heading+=2*math.pi*round((self.target[0]-self.heading[0])/(2*math.pi))
        self.angles=np.degrees([self.target,self.heading])
        self.csize=(896,426) if dual else (1096,568)
        self.map=Floor(self.sc,self.rows[:,1:3],*((432,230) if dual else (688,336)))
        with patch.object(camera,"visual",visual):
            self.cam=camera.Camera(SimpleNamespace(sc=self.sc,a=self.a),*self.csize)
        self.cam.cam.elevation=-33
        self.cam.cam.distance=1.45
        self.cam.cam.azimuth=119
        self.last=-1
    def close(self):self.cam.close()
    def chart(self,im,x,y,w,h,i,dual):
        d=ImageDraw.Draw(im)
        label(d,(x,y),"车身航向 / °",23,INK,"b")
        base=x+w-(261 if dual else 286)
        for dx,color,name in [(0,ORANGE,"规划参考"),(143,BLUE,"实测")]:
            d.line([base+dx,y,base+dx+25,y],color,5)
            label(d,(base+dx+32,y),name,19,SLATE)
        x0,y0=x+59,y+36
        x1,y1=x+w-5,y+h-38
        a0=math.floor((self.angles.min()-5)/30)*30
        a1=math.ceil((self.angles.max()+5)/30)*30
        sx=lambda t:x0+(x1-x0)*t/self.end
        sy=lambda a:y1-(y1-y0)*(a-a0)/(a1-a0)
        for b in self.m["angles"]:
            if "start_s" in b:
                d.rectangle((sx(b["start_s"]),y0,sx(b["end_s"]),y1),fill="#FFF0D4" if b["ok"] else "#FEE2D9")
        for a in [a0,(a1+a0)/2,a1]:
            v=sy(a)
            label(d,(x0-12,v),f"{a:.0f}",18,SLATE,"n","rm")
            d.line((x0,v,x1,v),LIGHT,1)
        xs=sx(self.t)
        for k,j,col in [(0,-1,ORANGE),(1,i,BLUE)]:
            end=j+1 if j>=0 else len(xs)
            if end>1:d.line(list(zip(xs[:end],sy(self.angles[k,:end]))),col,3,joint="curve")
        changes=np.r_[0,np.where(np.diff(self.rows[:,7]))[0]+1,len(self.t)]
        for a,b in zip(changes,changes[1:]):
            d.rectangle((xs[a],y1+8,xs[min(b,len(self.t)-1)],y1+18),MC[int(self.rows[a,7])])
            if not dual and xs[min(b,len(self.t)-1)]-xs[a]>118:
                label(d,((xs[min(b,len(self.t)-1)]+xs[a])/2,y1+32),MODES[int(self.rows[a,7])],17,MC[int(self.rows[a,7])],"m","mm")
        d.line([xs[i],y0-3,xs[i],y1+20],INK,2)
        dot(d,(xs[i],sy(self.angles[1,i])),6,BLUE)
        label(d,(x0,y1+32),"0",17,SLATE,"n")
        label(d,(x1,y1+32),f"{self.end:.2f} s",17,SLATE,"n","rm")
    def draw(self,im,t,offset):
        i=min(len(self.t)-1,np.searchsorted(self.t,t,side="right")-1)
        i=max(i,0)
        row=self.rows[i]
        _,xx,yy,a,ref,lat,v,mode,requested,gap,seg=row[:11]
        mode=int(mode)
        request=MODES[int(requested)]
        dual=self.dual
        x=offset
        w=928 if dual else 1864
        d=ImageDraw.Draw(im)
        card(d,(x,126,x+w,996 if not dual else 993))
        label(d,(x+24,166),self.name if self.name.startswith("V5") else ("V4 · "+self.name),29,INK,"b")
        label(d,(x+(304 if dual else 330),166),f"{self.t[i]:5.2f} / {self.end:5.2f} s",24,SLATE,"m")
        events=[b for b in self.m["angles"] if b.get("start_s",1.e9)<=self.t[i]<=b.get("end_s",-1)]
        moving=bool(self.sc["legs"][int(self.f["public_leg"][i])]["spin"])
        if t>=self.end:
            status=REASONS.get(self.m["failure"],self.m["failure"])
            color=ACCENT if self.m["ok"] else RED
        elif self.sc["id"]=="T10_681039" and abs(self.f["want_vx"][i])+abs(self.f["want_vy"][i])>1e-4 and abs(self.f["guard_vx"][i])+abs(self.f["guard_vy"][i])<1e-8:
            status,color="平移被限停",RED
        elif events and any(abs(math.degrees(wrap(a-ref)))>b["tolerance_deg"]+.0001 for b in events):
            status,color="强制区超差",RED
        else:
            status,color=("原地转向","#A15434") if moving else (("强制姿态",ORANGE) if events else ("自由姿态",ACCENT))
        label(d,(x+(650 if dual else 845),166),f"路段 {int(seg)+1}",22,SLATE,"b","rm")
        badge(d,x+(700 if dual else 900),166,status,color,size=21)
        if self.last!=i:
            self.cached=self.cam.frame(i)
            self.last=i
        im.paste(self.cached,(x+16,204))
        if dual:
            im.paste(self.map.frame(i,(xx,yy,a),ref),(x+16,746))
            self.chart(im,x+466,764,438,198,i,True)
            gaps=(156,144,131,142,116,146)
        else:
            label(d,(x+1144,167),"原始路径与车体轨迹",25,INK,"b")
            label(d,(x+1828,167),"俯视图   /   地图坐标",20,SLATE,"r","rm")
            im.paste(self.map.frame(i,(xx,yy,a),ref),(x+1148,204))
            for j,(txt,c) in enumerate([("规划航向",ORANGE),("实际朝向","#079C87"),("实际路径",BLUE),("障碍","#CD714E")]):
                left=x+1154+j*169
                d.line((left,573,left+25,573),c,6)
                label(d,(left+38,573),txt,19,SLATE)
            self.chart(im,x+1148,639,687,303,i,False)
            gaps=(176,175,171,185,169,154)
        y=660 if dual else 819
        pos=x+24
        delta=math.degrees(wrap(a-ref))
        for k,(ttl,val,col) in enumerate([("确认模态",MODES[mode],MC[mode]),("请求",request,INK),
              ("速度 m/s",f"{v:.3f}",INK),("横差 mm",f"{lat*1000 if abs(lat)>.00005 else 0:+.1f}",INK),
              ("角差 °",f"{delta if abs(delta)>.05 else 0:+.1f}",RED if events and abs(delta)>3.0001 else INK),
              ("净空 mm",f"{gap*1000:.1f}",RED if gap<.05 else INK)]):
            textstat(d,pos,y,ttl,val,col,size=27 if dual else 30)
            pos+=gaps[k]
        if not dual:
            d.line((x+26,903,x+1099,903),LIGHT,2)
            label(d,(x+25,949),"四轮反馈",21,INK,"b")
            label(d,(x+144,949),"° / rpm",18,SLATE,"m")
            for j,k in enumerate(["FL","FR","RL","RR"]):
                angle=math.degrees(self.a["wheels"][i,0,j])
                rpm=self.a["wheels"][i,1,j]
                label(d,(x+244+j*211,949),k,22,ACCENT,"m")
                label(d,(x+275+j*211,949),f"{angle:+5.1f}/{rpm:+5.1f}",21,INK,"m")

def render(paths,out,*,speed=2.,preview=None,title=None,skip=False):
    if not 0<speed<=10:raise ValueError("speed")
    dual=len(paths)==2
    panels=[]
    try:
        for path in paths:panels.append(Panel(path,dual))
        first=panels[0]
        if dual:
            assert np.array_equal(first.a["initial"],panels[1].a["initial"])
            assert first.sc["raw_xy"]==panels[1].sc["raw_xy"]
        duration=max(p.end for p in panels)
        def frame(t):
            img=Image.new("RGB",SIZE,BASE)
            d=ImageDraw.Draw(img)
            d.rectangle((0,0,1920,103),NAVY)
            label(d,(34,48),"WingModeRL",35,WHITE,"b")
            label(d,(281,50),"V5",31,MINT,"m")
            name=title or first.sc.get("label",first.sc["id"])
            if len(name)>29:name=name[:28]+"…"
            label(d,(352,48),first.sc["id"]+"   /   "+name,33,WHITE,"b")
            cfg=" / ".join(dict.fromkeys(p.data["profile"] for p in panels))
            label(d,(1883,49),f"{cfg}   ·   {first.data['seed']}   ·   {speed:g}×",25,"#B9E6DF","m","rm")
            for j,r in enumerate(panels):r.draw(img,t,28+(944 if dual else 0)*j)
            footer="MuJoCo 关节回放    /    轨迹与姿态按 20 ms 取样    ·    独立验收按 1 ms 复核    ·    色带表示确认模态    ·    柱体半透明显示"
            if first.path.name==HISTORICAL:footer="相同初态与原始折线    /    左侧为 V4 历史归档，超时后画面冻结    ·    右侧为本轮 V5，均保留 69 mm 预测保护"
            label(d,(35,1037),footer,21,SLATE)
            label(d,(1880,1037),"强制姿态区  /  浅黄通过   浅红未通过",21,SLATE,"r","rm")
            d.rectangle((0,1071,round(1919*min(t/duration,1)),1079),ACCENT)
            return img
        out=Path(out)
        out.parent.mkdir(exist_ok=True,parents=True)
        if preview is not None:
            frame(preview*duration).save(out)
            print("Frame",out)
            return
        if not (skip and out.exists()):
            tmp=out.with_suffix(".part.mp4")
            fps=25
            count=math.ceil(duration*fps/speed)+1
            cmd=["ffmpeg","-loglevel","error","-y","-f","rawvideo","-pix_fmt","rgb24","-s","1920x1080",
                 "-r",str(fps),"-i","-","-an","-c:v","libx264","-threads","2","-preset","veryfast",
                 "-crf","18","-pix_fmt","yuv420p","-movflags","+faststart",str(tmp)]
            start=time.perf_counter()
            with subprocess.Popen(cmd,stdin=subprocess.PIPE) as pipe:
                for n in range(count):
                    im=frame(n*speed/fps)
                    pipe.stdin.write(im.tobytes())
                for _ in range(32):pipe.stdin.write(im.tobytes())
                pipe.stdin.close()
                if pipe.wait()!=0:raise RuntimeError("ffmpeg failed")
            tmp.replace(out)
            print(out.name,count+32,"frames",round(time.perf_counter()-start,1),"s")
        return dict(movie=out.name,scene=first.sc["id"],speed=speed,sha256=sha(out),
                 traces=" | ".join(p.data["stamp"] for p in panels),
                 trace_hashes=" | ".join(p.data["trace_sha"] for p in panels))
    finally:
        for p in panels:p.close()

def movie_of(scene,prefix,dest):
    render([prefix],dest)


def find(tag,root):
    if tag==HISTORICAL:return Path(tag)
    for stage in STAGES:
        file=root/stage/tag
        if file.with_suffix(".json").is_file():return file
    raise FileNotFoundError(tag)


def preset(f,seed,method,profile="D2"):
    return f"{f}__{profile}__{seed}__{method}"
def gallery():
    def p(k,m="V5-OMNI",s=810001,r="D2"):return preset(k,s,m,r)
    return [
        ("01_P1_look_right",2,[p("P1")],"行进中朝右 · 第 3 到 7 米"),
        ("02_P4_ppo",2,[p("P4","P41003"),p("P4")],"连续直角 · 冻结 PPO 与全向闭环"),
        ("03_P8_spin",2,[p("P8")],"原地顺时针掉头 · 重合路径返程"),
        ("04_P9_inspection",3,[p("P9")],"多段姿态约束与原路返程"),
        ("05_P3_expert",2,[p("P3","Expert"),p("P3")],"固定 30° · 规则专家与全向闭环"),
        ("06_P4_opt",2,[p("P4","V5-OPT"),p("P4")],"主动换模与全向执行的配对对照"),
        ("07_P10_unseen",2,[p("P10_881900")],"封存随机折线 · 两段局部姿态"),
        ("08_T7_throat",3,[HISTORICAL,p("T7A",s=731001)],"狭窄直角 · 预测制动保护开启"),
        ("09_P1_bias",2,[p("P1",r="D2p"),p("P1",r="yaw_deg_5")],"左侧为估计位姿 · 右侧加入 5° 航向偏差"),
        ("10_T10_guard",3,[p("T10_681039",s=731001)],"触发制动保护 · 第五个点前停滞"),
    ]

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--results",type=Path,default=Y/"results")
    p.add_argument("--out",type=Path,help="Folder for gallery, single file for --tag or --personal")
    p.add_argument("--tag",nargs="+",help="1 or 2 archived episode tags")
    p.add_argument("--personal",type=Path,help="Folder with run.npz and metrics.json")
    p.add_argument("--only",type=int,nargs="+")
    p.add_argument("--speed",type=float)
    p.add_argument("--preview",type=float,help="Sample a still at this fraction of the simulation")
    p.add_argument("--resume",action="store_true")
    args=p.parse_args()
    if args.tag or args.personal:
        files=[args.personal/"run"] if args.personal else [find(z,args.results) for z in args.tag]
        assert len(files) in (1,2) and args.out is not None
        render(files,args.out,speed=args.speed or 2,preview=args.preview)
    else:
        out=args.out or Y/"videos"
        manifest=[]
        for i,(name,speed,tags,title) in enumerate(gallery(),1):
            if args.only and i not in args.only:continue
            files=[find(z,args.results) for z in tags]
            file=out/(name+(".png" if args.preview is not None else ".mp4"))
            info=render(files,file,speed=args.speed or speed,title=title,preview=args.preview,skip=args.resume)
            if info:manifest.append(info)
        if not args.only and manifest:table(out/"index.csv",manifest)
