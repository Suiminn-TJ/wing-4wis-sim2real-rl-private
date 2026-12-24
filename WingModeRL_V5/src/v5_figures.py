"""Publication-sized figures, generated from records. Colours always denote the same methods."""
from __future__ import annotations
import math
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.patches import Polygon,Rectangle,Circle,Patch
from matplotlib.lines import Line2D
from matplotlib import font_manager as fm
from common import load,table,ROOT
from metrics import fields
from v5_view import unpack,result_file
from v5_control import reference
from v5_archive import legacy_trace
from v5_stats import V,E,O,P,R,ORDER
from v5_exam import series

C="#087d6f"
B="#2b65ba"
K="#102c43"
G="#557080"
A="#cf7712"
RED="#b74735"
PALE="#e5edf0"
COLORS={V:C,O:B,E:"#8b66a9",R:"#ac6226",P:"#bf4a32","Omni":"#6286a2","Expert":"#6c7584"}
NAME={V:"V5 全向",O:"V5 预测选模",E:"V5 等限速选模",R:"V5 冻结迁移 ×3",P:"V4 PPO ×3","Omni":"V4 固定全向","Expert":"V4 规则专家"}
MODE={1:"#7663b3",5:C,3:"#af5437",2:"#3698bb"}
NAMES={1:"CRUISE",2:"CRAB",3:"SPIN",5:"OMNI"}
HEAT=LinearSegmentedColormap.from_list("clear",["#f5cdc0","#fbf2e3","#a8ded1","#087d6f"])


def setup():
    for f in ("/mnt/c/Windows/Fonts/msyh.ttc","/mnt/c/Windows/Fonts/msyhbd.ttc"):
        if Path(f).is_file():fm.fontManager.addfont(f)
    plt.rcParams.update({"font.family":"sans-serif","font.sans-serif":["Microsoft YaHei","Noto Sans CJK SC","DejaVu Sans"],
       "axes.unicode_minus":False,"font.size":10,"axes.spines.top":False,"axes.spines.right":False,"axes.edgecolor":"#c4d2d9",
       "axes.labelcolor":G,"axes.titlecolor":K,"axes.titlesize":12,"axes.titleweight":"bold","text.color":K,
       "xtick.color":G,"ytick.color":G,"xtick.major.size":0,"ytick.major.size":0,"axes.grid":True,"grid.alpha":.7,
       "grid.color":PALE,"grid.linewidth":.7,"legend.frameon":False,"axes.axisbelow":True,"lines.linewidth":1.6})


def finish(fig,folder,name):
    folder.mkdir(exist_ok=True,parents=True)
    fig.savefig(folder/(name+".png"),dpi=240,bbox_inches="tight",pad_inches=.15,facecolor="white")
    plt.close(fig)
    print(name,flush=True)


def caption(fig,title):
    fig.suptitle(title,fontsize=15,fontweight="bold",color=K)


def heat(ax,values,xlabels,ylabels,labels=None,size=10):
    z=np.asarray(values,float)
    ax.grid(False)
    ax.imshow(z,cmap=HEAT,vmin=0,vmax=1,aspect="auto")
    ax.set_xticks(range(len(xlabels)),xlabels)
    ax.set_yticks(range(len(ylabels)),ylabels)
    ax.xaxis.tick_top()
    ax.tick_params(pad=9)
    for r in range(z.shape[0]):
        for c in range(z.shape[1]):
            v=z[r,c]
            s=labels[r][c] if labels is not None else ("—" if not np.isfinite(v) else f"{v*100:.0f}")
            ax.text(c,r,s,ha="center",va="center",color=K if v<.83 or not np.isfinite(v) else "white",fontsize=size)
    for x in np.arange(.5,z.shape[1],1):ax.axvline(x,color="white",lw=2)
    for y in np.arange(.5,z.shape[0],1):ax.axhline(y,color="white",lw=2)
    for s in ax.spines.values():s.set_visible(False)


def performance(g,out,folder):
    z=[f"P{i}" for i in range(1,11)]
    rates=g.groupby(["model","group"]).ok.mean().unstack().reindex(index=ORDER,columns=z)
    rates["合计"]=g.groupby("model").ok.mean()
    rows=[]
    for m in ORDER:
        h=g[g.model==m]
        rows.append([f"{h[h.group==k].ok.sum()}/{(h.group==k).sum()}" for k in z]+[f"{h.ok.sum()/len(h)*100:.1f}%"])
    fig,ax=plt.subplots(figsize=(12.5,4.25),layout="constrained")
    heat(ax,rates.values,rates.columns,[NAME[q] for q in ORDER],rows,9.6)
    ax.axvline(8.5,color=K,lw=1.5)
    ax.axvline(9.5,color="white",lw=6)
    caption(fig,"标称任务通过数与完整分母")
    ax.set_xlabel("P1–P9 各 10 组初态     ·     P10 为 30 条封存折线 × 5 组初态     ·     ×3 表示三个冻结的训练种子",labelpad=12)
    finish(fig,out,"01_success")

    left=g[g.model==V]
    right=g[g.model=="Omni"]
    match=left.merge(right,on=["scene","seed"],suffixes=("_v","_b"))
    both=match[(match.ok_v==1)&(match.ok_b==1)]
    rms=both.groupby("group_v")[["dense_rms_m_v","dense_rms_m_b"]].mean().reindex(z)*1000
    counts=both.groupby("group_v").size().reindex(z)
    x=np.arange(len(z))
    fig,ax=plt.subplots(1,2,figsize=(13,4.2),width_ratios=[1.45,1],layout="constrained")
    for key,j in [(V,0),("Omni",1)]:
        ax[0].bar(x-.18+.36*j,rms.iloc[:,j],.33,color=COLORS[key],label=NAME[key])
    ax[0].set_xticks(x,[f"{k}\n{counts[k]} 对" for k in z],fontsize=9)
    ax[0].set_ylabel("轨迹误差 RMSE / mm")
    ax[0].set_title("双方均通过的同初态对照",loc="left")
    ax[0].legend(loc="upper left",ncol=2)
    ax[0].set_ylim(0,1.26*np.nanmax(rms))
    p=pd.read_csv(folder/"paired.csv")
    p=p[(p.scope=="all")&(p.a==O)&(p.b==V)&(p.subset=="both")].set_index("metric")
    keys={"elapsed_s":"任务时间","no_motion_s":"近静止时间","jerk_rms_m_s3":"加加速度 RMS",
          "steering_total_deg":"四轮转向总变化","slip_mean_m_s":"侧滑均值"}
    for i,k in enumerate(keys):
        r=p.loc[k]
        col=C if r.change_high_pct<0 else RED if r.change_low_pct>0 else G
        ax[1].plot([r.change_low_pct,r.change_high_pct],[i,i],lw=2.3,color=col)
        ax[1].scatter(r.change_pct,i,s=50,c=col,zorder=3,edgecolor="white",lw=.6)
        ax[1].text(r.change_high_pct+.36,i,f"{r.change_pct:+.1f}%",va="center",color=col)
    ax[1].axvline(0,color=K,lw=1)
    ax[1].set(yticks=range(len(keys)),yticklabels=keys.values(),xlabel="预测选模相对全向的均值变化 / %")
    ax[1].set_title("V5 运动品质差异与 95% 配对区间",loc="left")
    ax[1].set_xlim(min(-4,p.loc[list(keys),"change_low_pct"].min()-.8),p.loc[list(keys),"change_high_pct"].max()+3.6)
    ax[1].set_ylim(len(keys)-.6,-.4)
    finish(fig,out,"02_pairs")


def floor(ax,sc,pad=.2,labels=True):
    ax.set_aspect("equal",adjustable="box")
    ax.set_facecolor("#ebf0f2")
    rr=np.array(sc["world"]["free_rects"])
    for r in rr:
        ax.add_patch(Rectangle(r[:2],*(r[2:]-r[:2]),facecolor="white",edgecolor="none",zorder=0))
    for o in sc["world"]["objects"]:
        l,b,r,t=o["rect"]
        ax.add_patch(Rectangle((l,b),r-l,t-b,facecolor="#f0c7ba",edgecolor="#c07054",lw=.9,hatch="//"))
    xy=np.asarray(sc["raw_xy"],float)
    ax.plot(*xy.T,color="#97aebb",lw=2.7,linestyle="--")
    for a in sc["arrows"]:
        j=a["segment"]
        v=xy[j+1]-xy[j]
        v/=np.linalg.norm(v)
        qr=xy[j]+np.linspace(a["start"],a["end"],5)[:,None]*v
        ax.plot(*qr.T,color="#eaa334",lw=5,alpha=.7,solid_capstyle="butt")
        for p in qr[1:-1]:
            ax.arrow(*p,.20*math.cos(a["yaw0"]),.20*math.sin(a["yaw0"]),head_width=.075,
                     head_length=.08,width=.012,color=A,lw=.7,zorder=3)
    ax.scatter(*xy.T,s=22,color=K,zorder=4)
    ax.set_xlim(rr[:,0].min()-pad,rr[:,2].max()+pad)
    ax.set_ylim(rr[:,1].min()-pad,rr[:,3].max()+pad)
    if labels:ax.set(xlabel="X / m",ylabel="Y / m")
    else:ax.set(xticks=[],yticks=[])
    ax.grid(False)


def hull(ax,x,y,a):
    d=np.array([[.25,.2],[.25,-.2],[-.25,-.2],[-.25,.2]])
    c,s=np.cos(a),np.sin(a)
    ax.add_patch(Polygon(d@np.array([[c,s],[-s,c]])+[x,y],edgecolor=C,facecolor="#dcf6f1",lw=.8,zorder=5))
    ax.arrow(x-.16*c,y-.16*s,.26*c,.26*s,width=.015,head_width=.09,head_length=.09,color=K,zorder=6)


def bands(ax,m):
    for a in m["angles"]:
        if "start_s" in a:ax.axvspan(a["start_s"],a["end_s"],color="#fff0d1" if a["ok"] else "#fbdcd5",zorder=0)


def mode(ax,f,end):
    idx=np.r_[0,np.where(np.diff(f["mode"]))[0]+1,len(f["mode"])]
    for i,j in zip(idx,idx[1:]):
        a=f["time"][i]-f["dt"][i]
        b=f["time"][j-1]
        col=MODE[int(f["mode"][i])]
        ax.axvspan(a,b,0,.093,color=col,alpha=.9,lw=0)
    ax.set_xlim(0,end)


def p1(out,read):
    sc,r,m,t=read("P1")
    f=fields(t)
    fig=plt.figure(figsize=(12,7.4),layout="constrained")
    p=fig.subplots(3,1,height_ratios=[1.35,1.,.85])
    floor(p[0],sc,.05)
    p[0].plot(f["x"],f["y"],color=B,lw=1.8,zorder=4)
    for i in np.searchsorted(np.maximum.accumulate(f["x"]),np.arange(.0,10,.7)):
        hull(p[0],f["x"][i],f["y"][i],f["yaw"][i])
    p[0].set_xticks(range(11))
    p[0].text(5.,-.68,"强制朝向区 · 3 至 7 m",ha="center",color=A,weight="bold")
    p[0].set_title("P1    原始直线与车体姿态    /    每 0.7 m 取一次车身真值",loc="left")
    tsec=f["time"]
    for a in p[1:]:
        bands(a,m)
        a.set_xlim(0,tsec[-1])
    p[1].plot(tsec,np.degrees(t["tracking"][:,3]),lw=3,c=A,label="规划车头")
    p[1].plot(tsec,np.degrees(f["yaw"]),lw=1.7,c=B,label="实际车头")
    p[1].set(yticks=[0,-30,-60,-90],ylabel="地图航向 / °")
    p[1].legend(loc="upper right",ncol=2)
    p[1].text((m["angles"][0]["start_s"]+m["angles"][0]["end_s"])/2,-30,"朝右 90°",ha="center",color=A)
    p[2].plot(tsec,np.linalg.norm(t["qpos_qvel"][:,15:17],axis=1),color=C,label="车体平移速度")
    p[2].plot(tsec,np.abs(t["qpos_qvel"][:,20]),color=B,label="角速度绝对值")
    p[2].set(ylabel="m/s 与 rad/s",xlabel="仿真时间 / s",ylim=(-.012,.44))
    p[2].legend(loc="upper right",ncol=2)
    finish(fig,out,"03_look_right")


def comparison(out,read):
    fig,axes=plt.subplots(3,1,figsize=(12,6.9),layout="constrained",sharex=True)
    data=[read("P4",s) for s in ("P41003",O,V)]
    end=max(m["elapsed_s"] for sc,r,m,t in data)
    for ax,(sc,r,m,t),model in zip(axes,data,[P,O,V]):
        f=fields(t)
        mode(ax,f,end)
        bands(ax,m)
        ax.plot(f["time"],np.linalg.norm(t["qpos_qvel"][:,15:17],axis=1),color=COLORS[model])
        if m["elapsed_s"]<end:
            ax.axvspan(m["elapsed_s"],end,facecolor="#f0f3f5",alpha=.8)
            ax.text(.99,.71,"已结束",color=G,ha="right",transform=ax.transAxes)
        ax.set_title(("V4 PPO 41003" if model==P else NAME[model])+f"    /    换模 {m['switches']} 次    ·    近静止 {m['no_motion_s']:.2f} s    ·    区间最大角差 {m['max_constraint_deg']:.2f}°",loc="left")
        ax.set(ylim=(-.08,.58),ylabel="速度 / (m/s)")
    axes[-1].set_xlabel("仿真时间 / s")
    axes[0].legend(handles=[Patch(fc=MODE[j],label=NAMES[j]) for j in (1,2,5,3)],loc="upper right",ncol=4,fontsize=9)
    caption(fig,"P4    连续直角中的平移速度与确认模态    /    竖向阴影为强制区，浅红表示越限")
    finish(fig,out,"04_modes")


def wheels(out,read):
    sc,r,m,t=read("P9")
    f=fields(t)
    fig,axs=plt.subplots(4,1,figsize=(12.3,7.9),layout="constrained",sharex=True)
    x=f["time"]
    for a in axs:
        bands(a,m)
        a.set_xlim(0,x[-1])
    for j,(color,name) in enumerate(zip([C,A,B,"#a14573"],["FL 左前","FR 右前","RL 左后","RR 右后"])):
        axs[0].plot(x,np.degrees(t["wheels"][:,0,j]),color=color,lw=1.1,label=name)
        axs[1].plot(x,t["wheels"][:,1,j],color=color,lw=1.1)
    axs[0].set(ylabel="实际转角 / °",ylim=(-107,142),yticks=[-100,-50,0,50,100])
    axs[0].legend(ncol=4,loc="upper center",fontsize=9,borderaxespad=0)
    axs[1].set_ylabel("轮速 / rpm")
    axs[2].plot(x,1000*np.max(np.abs(t["wheels"][:,9]),axis=1),lw=1.0,color=B)
    axs[2].set_ylabel("最大侧滑 / (mm/s)")
    axs[3].plot(x,f["clearance"]*1000,color=C)
    axs[3].axhline(50,color=RED,ls="--",lw=1.2,label="实体净空底线 50 mm")
    axs[3].set(ylabel="实测净空 / mm",xlabel="仿真时间 / s",ylim=(0,None))
    axs[3].legend(loc="upper right")
    caption(fig,"P9    复合巡检的四轮状态、侧滑和净空    /    20 ms 记录，阴影为强制朝向区间")
    finish(fig,out,"05_wheels")


def spin(out,read,results):
    sc,r,m,t=read("P8")
    f=fields(t)
    fig,ax=plt.subplots(1,2,figsize=(12.3,4.4),layout="constrained",width_ratios=[1.6,1])
    q=m["turns"][0]
    tsec=f["time"]
    k=np.flatnonzero(f["public_leg"]==q["leg"])
    a,b=tsec[k[0]],tsec[k[-1]]
    theta=np.unwrap(f["yaw"])*180/np.pi
    ax[0].plot(tsec,theta,color=B,label="展开后的真值航向")
    ax[0].axvline(a,c=G,ls="--",label="控制器的转向段起止")
    ax[0].axvline(b,c=G,ls="--")
    ax[0].axvspan(q["start_s"],q["end_s"],color="#e2f3ee",label="独立验收转向窗口")
    ax[0].axhline(-180,c=A,lw=1.2,ls=":")
    ax[0].set(xlim=(a-1,b+2.8),ylim=(-200,16),yticks=[0,-45,-90,-135,-180],xlabel="时间 / s",ylabel="车身航向 / °")
    ax[0].legend(fontsize=9,loc="upper right",bbox_to_anchor=(.81,1.))
    ref=np.array(sc["legs"][q["leg"]]["x1"])
    for seed in range(810001,810011):
        _,_,_,u=unpack(result_file("P8",V,seed,root=results))
        ff=fields(u)
        mask=ff["public_leg"]==q["leg"]
        dxy=(np.column_stack((ff["x"][mask],ff["y"][mask]))-ref)*1000
        ax[1].plot(*dxy.T,color=C,alpha=.75,lw=1)
        ax[1].scatter(*dxy[0],c=B,s=22)
        ax[1].scatter(*dxy[-1],c=A,s=22)
    ax[1].scatter(0,0,c=K,marker="+",s=90,lw=1.6)
    ax[1].set(xlabel="相对指定转心 X / mm",ylabel="相对指定转心 Y / mm")
    ax[1].set_aspect("equal",adjustable="datalim")
    ax[1].legend(handles=[Line2D([],[],marker="o",color=B,ls="",label="进入转向段"),Line2D([],[],marker="o",color=A,ls="",label="离开转向段")],loc="upper right",fontsize=9)
    caption(fig,"P8    顺时针掉头    /    左图为初态 810001，右图为十组初态按控制段切出的转心轨迹")
    finish(fig,out,"06_pivot")


def narrow(out,results):
    fig,ax=plt.subplots(2,2,figsize=(12.5,6.6),layout="constrained")
    sc,old,m4,archive,view=legacy_trace()
    sc,r,m5,t=unpack(result_file("T7A",V,731001,stage="regression",root=results))
    assert np.array_equal(archive["initial"],t["initial"])
    floor(ax[0,0],sc,.08)
    for data,col,name in [(t,C,"本轮 V5 全向"),(archive,RED,"历史 V4 固定全向")]:
        f=fields(data)
        style="-" if data is t else "--"
        ax[0,0].plot(f["x"],f["y"],ls=style,c=col,lw=2.2,zorder=4,label=name)
        ax[0,0].scatter(f["x"][-1],f["y"][-1],s=48,c=col,zorder=5)
        ax[1,0].plot(f["time"],1000*f["clearance"],ls=style,c=col,label=name)
        ax[0,1].plot(f["time"],np.hypot(*data["qpos_qvel"][:,15:17].T),ls=style,c=col,label=name)
    ax[0,0].set_title("T7A    窄直角的实际轨迹",loc="left")
    ax[0,0].legend(fontsize=8.5,loc="upper left")
    ax[0,1].set_title("T7A    保守入弯的速度代价",loc="left")
    ax[0,1].legend(fontsize=9)
    ax[0,1].set(xlabel="仿真时间 / s",ylabel="平移速度 / (m/s)",xlim=(0,m5["elapsed_s"]))
    ax[1,0].axhline(50,c=RED,ls=":",lw=1.3,label="实体净空底线 50 mm")
    ax[1,0].axhline(69,c=A,ls=":",lw=1.3,label="预测保护阈值 69 mm")
    ax[1,0].set(ylabel="实际净空 / mm",xlabel="仿真时间 / s",ylim=(43,122),xlim=(0,m5["elapsed_s"]))
    ax[1,0].legend(loc="upper right",fontsize=8.6)
    ax[1,0].set_title("T7A    当前几何间隙与预测门限分开判读",loc="left")
    s,_,m,t=unpack(result_file("T10_681039",V,731001,stage="regression",root=results))
    f=fields(t)
    pos=s["raw_xy"][4]
    gap=np.linalg.norm(t["trace"][:,2:4]-pos,axis=1)*1000
    ax[1,1].plot(f["time"],np.hypot(f["want_vx"],f["want_vy"])*1000,c=A,label="平移请求")
    ax[1,1].plot(f["time"],np.hypot(f["guard_vx"],f["guard_vy"])*1000,c=B,label="经保护后的平移请求")
    ax[1,1].plot(f["time"],gap,c=C,label="距第 5 个点 / mm")
    ax[1,1].set(xlim=(16,m["elapsed_s"]),ylim=(-3,82),xlabel="仿真时间 / s",ylabel="速度 / (mm/s) 与距离 / mm")
    ax[1,1].set_title("T10_681039    仍有请求，车心在点前停滞",loc="left")
    ax[1,1].legend(loc="upper right",fontsize=8.6)
    finish(fig,out,"07_clearance")


def unseen(out,df,results):
    tasks=sorted(set(df[df.group=="P10"].scene))
    assert len(tasks)==30
    fig,axs=plt.subplots(5,6,figsize=(14,10.3),layout="constrained")
    for name,a in zip(tasks,axs.ravel()):
        sc,_,m,t=unpack(result_file(name,V,810001,root=results))
        floor(a,sc,.08,False)
        f=fields(t)
        a.plot(f["x"],f["y"],c=B,lw=1.65)
        # Use one actual pose at each entry.
        for x in m["angles"]:
            if "start_s" in x:
                i=np.searchsorted(f["time"],x["start_s"])
                hull(a,f["x"][i],f["y"][i],f["yaw"][i])
        h=df[(df.scene==name)&(df.model==V)]
        a.set_title(name[4:]+"    "+str(h.ok.sum())+" / "+str(len(h)),fontsize=9.7,pad=3)
    caption(fig,"30 条独立折线    /    蓝线为初态 810001 的轨迹，车身标在姿态区入口，标题为五组初态通过数")
    finish(fig,out,"08_unseen")


def stress(out,df):
    g=df[(df.stage=="stress")&(df.model==V)]
    names=["P1","P4","P7","P8","T7A","P10_881900"]
    keys={"D2p":"估计位姿","position_mm_5":"平移 5 mm","position_mm_15":"平移 15 mm","position_mm_30":"平移 30 mm","position_mm_50":"平移 50 mm",
        "yaw_deg_0p5":"航向 0.5°","yaw_deg_1p5":"航向 1.5°","yaw_deg_3":"航向 3°","yaw_deg_5":"航向 5°",
        "pose_ms_40":"位姿延迟 40 ms","pose_ms_80":"位姿延迟 80 ms","pose_ms_140":"位姿延迟 140 ms",
        "pose_ms_160":"位姿延迟 160 ms","pose_ms_240":"位姿延迟 240 ms","tag_ticks_10":"标签 5 Hz","tag_ticks_20":"标签 2.5 Hz",
        "rpm_sd_2":"转速噪声 2 rpm","steer_sd_deg_2":"转角噪声 2°",
        "steering_ms_60":"转向延迟 60 ms","steering_ms_120":"转向延迟 120 ms","drive_ms_60":"驱动延迟 60 ms",
        "drive_ms_120":"驱动延迟 120 ms","link_ms_40":"双向各 40 ms","link_ms_80":"双向各 80 ms",
        "jitter_ms_100":"上行抖动 100 ms","mu_0p65":"摩擦系数 0.65","mu_0p45":"摩擦系数 0.45","mu_0p3":"摩擦系数 0.30",
        "mass_1p25":"质量 ×1.25","inertia_1p3":"惯量 ×1.30","asym":"四轮转向不一致","mode_ms_200":"模态反馈迟 200 ms",
        "combo_mild":"组合扰动 1","combo_edge":"组合扰动 2"}
    assert set(g.profile)==set(keys)
    fig,ax=plt.subplots(1,2,figsize=(13.5,7.75),layout="constrained")
    for i in (0,1):
        sel=list(keys)[i*17:(i+1)*17]
        a=g.groupby(["profile","scene"]).ok.sum().unstack().reindex(index=sel,columns=names)
        assert a.notna().all().all()
        heat(ax[i],a.to_numpy()*.2,["P1","P4","P7","P8","T7A","P10*"],[keys[k] for k in sel],a.astype(int).values,10.4)
    caption(fig,"V5 全向    /    每格为五组初态中的通过数，P10* 固定为 881900")
    finish(fig,out,"09_stress")

    fig,ax=plt.subplots(2,2,figsize=(12.5,6.7),layout="constrained")
    sets=[([0,5,15,30,50],["D2p","position_mm_5","position_mm_15","position_mm_30","position_mm_50"],"位置偏置 / mm"),
          ([0,.5,1.5,3,5],["D2p","yaw_deg_0p5","yaw_deg_1p5","yaw_deg_3","yaw_deg_5"],"航向偏置绝对值 / °"),
          ([0,40,80,140,160,240],["D2p","pose_ms_40","pose_ms_80","pose_ms_140","pose_ms_160","pose_ms_240"],"额外位姿延迟 / ms"),
          ([1.,.65,.45,.30],["D2p","mu_0p65","mu_0p45","mu_0p3"],"摩擦系数")]
    for j,(x,names,title) in enumerate(sets):
        a=ax.flat[j]
        for model in (V,O):
            sub=df[(df.stage=="stress")&(df.model==model)].groupby("profile").ok.mean().reindex(names)*100
            assert sub.notna().all()
            a.plot(x,sub,c=COLORS[model],marker="o" if model==V else "s",lw=2.6 if model==V else 1.4,
                   ms=7 if model==V else 4.5,label=NAME[model],ls="-" if model==V else "--",markerfacecolor="white")
        a.set(xlabel=title,xticks=x,yticks=[0,25,50,75,100],ylabel="通过率 / %",ylim=(-4,107))
        if j==3:a.invert_xaxis()
    ax[0,0].legend(loc="lower left",ncol=2)
    caption(fig,"单因素扰动下的任务通过率    /    每点 6 条路线 × 5 组初态，连线仅用于阅读")
    finish(fig,out,"10_boundary")


def losses(out,base):
    df=pd.read_csv(base/"diagnostic/moving_loss.csv")
    fig,ax=plt.subplots(1,2,figsize=(12.6,4.1),layout="constrained")
    for j,(k,ttl) in enumerate([("freeze_pose","保持最后一帧位姿"),("blank_scan","不再接收有效扫描")]):
        tag="P1__"+k+"__810001__V5-OMNI"
        m=df[df.tag==tag].iloc[0]
        with np.load(base/"diagnostic/records"/(tag+".npz")) as t:
            f=fields(t)
            x=f["time"]-m.fault_time_s
            a=ax[j]
            a.plot(x,np.hypot(f["guard_vx"],f["guard_vy"]),ls="--",c=B,label="保护后的平移指令")
            a.plot(x,np.hypot(*t["qpos_qvel"][:,15:17].T),c=C,label="车体实际速度")
        a.axvline(0,c=RED,lw=1.2,ls=":",label="输入中断")
        a.axvline(m.detection_ms/1000,c=A,lw=1.2,ls="-.",label="触发交权")
        a.axvspan(0,m.stable_ms/1000,color="#fdf0d7",zorder=0)
        a.set(xlim=(-.32,1.2),ylim=(-.005,.42),xlabel="相对输入中断的时间 / s",ylabel="平移速度 / (m/s)")
        a.set_title(ttl+f"    ·    最大位移 {m.drift_mm:.1f} mm",loc="left")
        a.legend(loc="upper right",fontsize=9)
    caption(fig,"P1    行驶中断流与制动    /    补充诊断，初态 810001")
    finish(fig,out,"11_stop")


def figures(base,df,proto,results):
    setup()
    out=base/"figures"
    nominal=df[df.stage=="nominal"]
    def read(k,method=V):return unpack(result_file(k,method,810001,root=results))
    performance(nominal,out,base/"tables")
    p1(out,read)
    comparison(out,read)
    wheels(out,read)
    spin(out,read,results)
    narrow(out,results)
    unseen(out,nominal,results)
    stress(out,df)
    if (base/"diagnostic/moving_loss.csv").exists():losses(out,base)
