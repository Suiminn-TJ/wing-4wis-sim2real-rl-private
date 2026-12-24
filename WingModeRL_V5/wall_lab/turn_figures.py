"""Planner and guard figures from the stored V5 trials. Render via render_findings."""
import numpy as np
from matplotlib.patches import Circle
from v5_figures import K,B,C,A,G,RED,finish
from metrics import fields
from compare import read
from render_findings import page,episode,OUT

def panels(fig,caps,units):
    grid=fig.add_gridspec(2,2,left=.09,right=.957,bottom=.146,top=.763,hspace=.65,wspace=.27)
    axes=[fig.add_subplot(grid[i//2,i%2]) for i in range(4)]
    for ax,title,units in zip(axes,caps,units):
        ax.set_title(title,loc="left",fontsize=11.3,pad=9,weight="bold")
        ax.set_ylabel(units)
    return axes

def entry():
    root="P10_1148306__fresh_join__1149701__"
    fig=page("确定转向的起始姿态，让车头在进点前稳定下来",
        "同一条双朝向折线，沿途两处标注均满足要求。上排以首次进入 50 mm 范围为零时刻，下排保留各自的仿真时间。",
        "P10_1148306   ·   初态 1149701   ·   原线、指定朝向、退出朝向不变。进点角按各自规划的转向起始角计算，程序每 20 ms 核验一次。",7.9)
    ax=panels(fig,("首次进点时与计划起始角的差距","车心到原始拐点的距离","实际朝向与各自的转向起点","车体平移指令经过保护后的大小"),
        ("绝对偏差 / °","距离 / mm","车头角 / °","速度 / (m/s)"))
    for ia,(code,name,col) in enumerate((("X17M","先边走边转",B),("X17A","先稳住朝向",C))):
        sc,_,m,t=episode(root+code)
        f=fields(t)
        turn,=[e for e in m["segments"] if e["rotation"]]
        p=sc["legs"][turn["leg"]]
        i=round(turn["start_s"]/.02)-2
        x,y=p["x0"]
        now=f["time"]
        approach=np.arange(i-85,i+1)
        deg=np.degrees(np.unwrap(f["yaw"]))
        diff=np.abs(np.degrees(np.angle(np.exp(1j*(f["yaw"]-p["theta0"])))))
        gap=np.hypot(f["x"]-x,f["y"]-y)*1000
        assert abs(turn["start_error_deg"]-diff[i])<1.e-8 and gap[i-1]>50>=gap[i]
        assert m["ok"]==ia
        for a,vals in zip(ax[:2],(diff,gap)):
            a.plot(now[approach]-now[i],vals[approach],color=col,lw=2,label=code+"   "+name)
            a.scatter(0,vals[i],color=col,edgecolor="white",s=32,lw=.7,zorder=5)
            a.set(xlabel="相对进点时间 / s",xlim=(-1.72,.29))
        ax[0].annotate(f"{diff[i]:.2f}°",(0,diff[i]),xytext=(5,4 if not ia else -1),textcoords="offset points",color=col,fontsize=9.6,weight="bold")
        for a,vals in zip(ax[2:],(deg,np.hypot(f["guard_vx"],f["guard_vy"]))):
            a.plot(now,vals,color=col,lw=1.8 if ia else 1.5,alpha=.94)
            a.scatter(now[i],vals[i],color=col,s=28,edgecolor="white",lw=.5,zorder=5)
            a.set(xlim=(0,29),xlabel="仿真时间 / s")
        start=np.degrees(p["theta0"])
        ax[2].plot([now[i]-.9,now[i]+.9],[start,start],lw=1.25,ls="--",color=col)
        ax[2].annotate(f"{now[i]:.2f} s  /  {start:.1f}°",(now[i],start),xytext=(7,7),textcoords="offset points",color=col,fontsize=9)
    for a,cut,note in ((ax[0],3,"3°"),(ax[1],50,"50 mm")):
        a.axhline(cut,color=RED,ls="--",lw=1.1,alpha=.9)
        a.annotate(note,(-1.66 if cut==3 else .045,cut),xytext=(0,4),textcoords="offset points",color=RED,fontsize=9)
    ax[0].legend(loc="upper right",frameon=False,fontsize=9)
    ax[2].set_ylim(-181,-36)
    finish(fig,OUT,"entry")

def guard():
    import drawing_check as d
    import station_check as station
    from arrival_direct import SPEC
    import json
    records=read(SPEC/"clearance.csv")
    assert len(records)==2
    fig=page("两个无法在原路径点满足静态保护要求的例子",
        "上排放大第 5 个路径点。虚线为距某个边界样点仅 274 mm 的位置，进入圆内时，任何车头方向都不能精确通过。",
        "D2   ·   V5-OMNI+   ·   初态 731001   ·   200 mm 内切圆半径 + 5 mm 离散余量 + 69 mm 保护要求。图示只给出必要条件，不代表停车距离。",8.15)
    ax=panels(fig,tuple(r["scene"]+"　/　静态上界 "+f'{r["any_yaw_upper_m"]*1000:.1f} mm' for r in records)+
          ("有序路程长期不再推进","接近终点时触发停滞保护"),
          ("相对地图 Y / mm","相对地图 Y / mm","速度 / (mm/s)","速度 / (mm/s)"))
    for k,r in enumerate(records):
        j=next(x for x in d.jobs() if x["scene"]==r["scene"] and x["seed"]==731001)
        sc=d.prepared(j["scene"])[0]
        _,old,_=d.previous(j,sc,"",True)
        m,t=station.restore(d.OUT/"regression"/(j["tag"]+"+"),old)
        f=fields(t)
        center=np.asarray(json.loads(r["xy"]) if isinstance(r["xy"],str) else r["xy"])
        q=np.asarray(json.loads(r["boundary"]) if isinstance(r["boundary"],str) else r["boundary"])
        radius=r["radius_m"]+r["pad_m"]+r["guard_m"]
        z=m["stats"]
        assert z["failure"] in ("station_stall","no_progress") and z["released"]
        h=ax[k]
        h.add_patch(Circle(1000*(q-center),radius*1000,facecolor="#fce8e5",edgecolor=RED,ls="--",lw=1.25))
        h.plot(*((np.array(sc["raw_xy"])-center)*1000).T,ls="--",color=G,lw=1.4,label="原线")
        path=1000*(np.c_[f["x"],f["y"]]-center)
        h.plot(*path.T,color=B,lw=2.2,label="实际车心")
        h.scatter(*path[-1],color=B,s=43,edgecolor="white",lw=.8,zorder=8)
        h.scatter(0,0,marker="X",color=RED,s=60,zorder=8)
        h.text(-92,-21,f'至少还差 {r["shortfall_m"]*1000:.2f} mm',color=RED,fontsize=9,va="center")
        h.set(xlim=(-98,130),ylim=(-35,68),aspect="equal",xlabel="相对地图 X / mm")
        h.legend(loc="upper left",fontsize=8.7,frameon=False)
        a=ax[k+2]
        stop=z["abort_at_s"]
        a.axvspan(stop,z["elapsed_s"],color="#DFF3EC")
        for prefix,col,name in (("want",A,"请求"),("guard",C,"放行")):
            speed=1000*np.hypot(f[prefix+"_vx"],f[prefix+"_vy"])
            a.plot(f["time"],speed,lw=1.6,color=col,label=name)
        a.axvline(stop,color=G,ls="--",lw=.9)
        a.text(.97,.93,f'{stop:.2f} s 请求退出\n{z["elapsed_s"]:.2f} s 交权',ha="right",va="top",transform=a.transAxes,fontsize=9,color=K)
        a.set(xlim=(max(0,stop-18),z["elapsed_s"]+.25),xlabel="仿真时间 / s")
        a.legend(loc="upper center",frameon=False,ncol=2,fontsize=9)
    finish(fig,OUT,"guard")

def matched():
    from arrival_study import E
    from joined_study import E as prior
    from v5_figures import plt
    fig=page("原线保持不变时，两次改动分别带来了什么",
        "两轮均为 1.7 m 逐束测距、同机标定与组合扰动。保留每条路线的全部初态。右侧为按进入转向区时仍在转动而筛选的专项。",
        "区间为新方案减去基准的 95% 配对重采样区间，重复 10,000 次。成功率用全部配对，其余只用双方均通过的配对。两组路线的难度不能直接横比。",7.6)
    rows=(("success_pp","成功率 / %",1,1,1),("elapsed_s","任务时间 / s",1,2,-1),
          ("no_motion_s","非驻留近停 / s",1,2,-1),("jerk_rms_m_s3","加加速度 / (m/s³)",1,2,-1),
          ("steering_total_deg","每轮累计转角 / °",1,1,-1),("slip_mean_m_s","侧滑 / (mm/s)",1e3,3,-1),
          ("dense_rms_m","横向 RMSE / mm",1e3,2,-1),("clearance_mm","最小净空 / mm",1,2,1))
    for i,(source,g,u,v,caption) in enumerate(((prior,"fresh_join","X17P","X17M","01　短间隔双朝向　/　联合安排转向"),
                                  (E,"fresh_entry","X17M","X17A","02　进点姿态专项　/　进点前稳住朝向"))):
        records={z["metric"]:z for z in read(source/"paired.csv") if (z["group"],z["source"],z["variant"])==(g,u,v)}
        first=records["success_pp"]
        ax=fig.add_axes([.048+.464*i,.116,.444,.667])
        ax.set(xlim=(0,1),ylim=(0,1));ax.axis("off")
        axis_color=B if not i else C
        ax.text(.003,1,caption,weight="bold",color=K,fontsize=11.9,va="top")
        n,pp=first["matched"],first["paired_pass"]
        ax.text(.003,.909,f'30 条路线  /  {n} 组配对  /  共同通过 {pp} 组  /  新增通过 {first["gained"]} 组，退步 {first["lost"]} 组',color=G,fontsize=9.2)
        ax.add_patch(plt.Rectangle((0,.789),1,.080,color=axis_color,lw=0))
        for x,t in ((.013,"指标"),(.488,u),(.651,v),(.988,"差值的 95% 区间")):
            ax.text(x,.83,t,ha="left" if x<.05 else "right",color="white",weight="bold",fontsize=9.2,va="center")
        for k,(key,label,mult,digits,sign) in enumerate(rows):
            r=records[key]; y=.74-.091*k
            if k%2:ax.add_patch(plt.Rectangle((0,y-.045),1,.091,color="#f0f5f8",lw=0))
            lo,hi=mult*r["low"],mult*r["high"]
            hue=C if min(sign*lo,sign*hi)>0 else RED if max(sign*lo,sign*hi)<0 else G
            ax.text(.013,y,label,va="center",color=K,fontsize=9.0)
            for x,key2 in ((.488,"mean_source"),(.651,"mean_variant")):
                val=mult*r[key2]
                ax.text(x,y,f"{val:.{digits}f}",ha="right",va="center",color=K,fontsize=9.05,weight="bold" if x>.5 else "normal")
            ax.text(.988,y,f"[{lo:.{digits}f}, {hi:.{digits}f}]",ha="right",va="center",color=hue,fontsize=8.9)
        ax.text(.013,.002,"区间颜色",fontsize=8.8,color=G)
        for x,c,t in ((.184,C,"改善"),(.30,RED,"退步"),(.42,G,"包含零")):
            ax.scatter(x,.012,s=21,facecolor=c,zorder=4)
            ax.text(x+.022,.002,t,fontsize=8.8,color=G)
    finish(fig,OUT,"matched")

def reach():
    from v5_figures import plt
    from plan_wall import W
    fig=page("失锁前的一次测量，能否预示整条路线的结果",
        "选取进点方案在两组短间隔折线中的全部 15 次失锁。左侧仅重算末帧测量，右侧从相同初态重新执行整条路线。颜色表示通过比例。",
        "两条路线反复使用了原始初态，结果不代表一般环境的发生率。有效测距是模拟墙面回波的截断距离，不能解释为真实传感器量程下限。",7.2)
    first=read(W/"evidence/support/single_change.csv")
    full=read(W/"support_range/evidence/groups.csv")
    routes=[("fresh_join","P10_1148304"),("fresh_entry","P10_1163461")]
    for k,(title,labels,values,note) in enumerate([
        ("01　独立改变最后一帧的输入",["原始条件","仅去除测距噪声","仅取消随机丢点","同时去除两项","有效测距 3.4 m"],
         [[next((u["valid"],u["n"]) for u in first if u["profile"]==g and u["change"]==v) for g,_ in routes]
            for v in ("original","no_noise","no_dropout","clean","more_range")],"单帧匹配通过次数 / 原失锁次数"),
        ("02　改变全程回波范围并重跑",["原始 1.7 m","增至 2.0 m","增至 2.4 m","增至 3.4 m"],
         [[next((u["passed"],u["n"]) for u in full if u["scene"]==name and u["range_m"]==v) for _,name in routes]
            for v in (1.7,2.,2.4,3.4)],"整条路线通过次数 / 原失锁次数")
    ]):
        ax=fig.add_axes([.048+k*.478,.14,.436,.635])
        ax.set(xlim=(0,1),ylim=(0,1));ax.axis("off")
        ax.text(.008,1.,title,color=K,fontsize=12,weight="bold",va="top")
        ax.text(.008,.91,note,color=G,fontsize=10,va="top")
        for j,(_,name) in enumerate(routes):ax.text(.537+j*.293,.764,name,color=K,fontsize=9.6,ha="center")
        step=.69/len(values)
        for i,(label,items) in enumerate(zip(labels,values)):
            y=.713-(i+.5)*step
            ax.text(.009,y,label,ha="left",va="center",fontsize=10.1,color=K)
            for j,(n,total) in enumerate(items):
                x=.537+j*.293
                color=C if n==total else RED if not n else "#F7D9BB"
                ax.add_patch(plt.Rectangle((x-.142,y-.48*step),.284,.94*step,color=color,lw=0))
                ax.text(x,y,f"{n} / {total}",ha="center",va="center",weight="bold",fontsize=12,color="white" if n in (0,total) else K)
    finish(fig,OUT,"reach")

def wheels():
    tag="P10_1213001__fresh_tour__1219701__X17A"
    sc,row,z,t=episode(tag)
    from wheel_diagnosis import accounting
    totals,events=accounting(sc,t,z,tag)
    f=fields(t);s=f["time"];w=t["wheels"]
    r=next(a for a in events if a["start_s"]<17.<a["end_s"])
    axle=("FL","FR","RL","RR").index(r["peak_wheel"])
    line=r["peak_wheel"]
    u=np.hypot(f["guard_vx"],f["guard_vy"])
    speed=np.linalg.norm(t["qpos_qvel"][:,15:17],axis=1)
    fig=page("车体速度接近零时，后轮正在调整滚动方向",
        f"巡检折返   /   {tag.split('__')[0]}   /   初态 1219701   /   1.7 m 组合扰动。橙色区间为一次连续近停，共 {r['span_s']:.2f} 秒。全过程来自已保存的 MuJoCo 物理状态。",
        f"这次执行的非驻留近停共 {totals['idle_s']:.2f} 秒。至少一轮转角跨度达到 120° 的近停区间合计 {totals['swing_120_s']:.2f} 秒。区间重叠只能描述同期行为，不能全部视为可省时间。",7.9)
    axes=panels(fig,["安全检查后仍保留平移请求","四轮驱动转速目标暂时归零","实际舵角穿过零位后进入另一侧","同一轮以反向滚动继续行驶"],
                ["平移速度 / (mm/s)","最高绝对目标转速 / rpm","实际舵角 / °","转速 / rpm"])
    for ax in axes:
        ax.axvspan(r["start_s"],r["end_s"],alpha=.85,color="#fcebd4",lw=0,zorder=0)
        ax.set_xlim(15.0,19.5);ax.set_xlabel("仿真时间 / s")
    axes[0].plot(s,1000*u,c=B,lw=1.65,label="通过保护的请求")
    axes[0].plot(s,1000*speed,c=C,lw=2.,label="实际平移")
    axes[0].set_ylim(-10,355)
    axes[1].plot(s,abs(w[:,4]).max(axis=1),c=B,lw=1.8)
    axes[1].set_ylim(-1,58)
    for k,(label,color) in enumerate(zip(("FL","FR","RL","RR"),(B,G,RED,C))):
        axes[2].plot(s,np.degrees(w[:,0,k]),color=color,lw=2 if k==axle else 1.15,label=label)
    axes[2].set_ylim(-116,116)
    axes[3].axhline(0,c="#8f9ba5",lw=.7)
    axes[3].plot(s,w[:,4,axle],c=B,lw=1.5,label=line+" 目标")
    axes[3].plot(s,w[:,1,axle],c=RED,lw=1.8,label=line+" 实测")
    for i in (0,2,3):axes[i].legend(loc="best",ncol=2,fontsize=8.1,frameon=False)
    finish(fig,OUT,"wheels")
