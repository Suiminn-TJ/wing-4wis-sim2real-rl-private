"""High-resolution illustrations from locked records. No simulation or score changes."""
import argparse
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle
from v5_figures import setup,plt,K,B,C,A,G,PALE,RED,finish
from v5_exam import series
from v5_plan import samples
from v5_faults import details
from metrics import fields
from common import load
from compare import read
from replay_wall import unpack,VIRTUAL,registered
from qualify import W,verify
from countercheck import cast
from sweep_sensor import projection
from sweep import phases
from ranger import Scan
from scenes import fixture

PURPLE="#7648bd"
OUT=W/"plots"

def episode(tag):return unpack(VIRTUAL/tag)

def page(title,subtitle,note,h=7.15):
    fig=plt.figure(figsize=(12.6,h))
    fig.text(.048,.948,title,fontsize=18,weight="bold",va="top",color=K)
    fig.text(.049,.881,subtitle,color=G,fontsize=10.4,va="top")
    fig.text(.951,.94,"WingModeRL    /    V5",ha="right",color=C,weight="bold",fontsize=10)
    fig.text(.05,.034,note,va="bottom",color=G,fontsize=9.2)
    return fig

def right():
    tag="DeviceRight__look_right__1046801__V17"
    sc,_,m,t=episode(tag)
    a=m["angles"][0]
    tt,q=series(t)
    x,y=q[:,:2].T
    yaw=np.degrees(q[:,2])
    device=yaw+sc["input"]["device_yaw_deg"]
    fig=page("车体向东行驶，设备在第 3 至 7 米朝向南侧",
        "设备相对车头左偏 25°　 /　 车头目标 −115°　 /　 定位坐标系偏转 −3°　 /　 有效测距 1.7 m",
        f'V17   ·   初态 1046801   ·   {a["samples"]:,} 个区间采样及过界插值点   ·   已知设备安装角。图中角度按真实仿真姿态计算，未评估补图质量。')
    grid=fig.add_gridspec(2,2,width_ratios=[1.4,1],height_ratios=[.88,1.15],left=.092,right=.965,top=.784,bottom=.147,hspace=.56,wspace=.29)
    ax=fig.add_subplot(grid[0,:])
    ax.set(xlim=(-.40,10.65),ylim=(-.74,.62),yticks=[])
    ax.axis("off")
    ax.axvspan(3,7,color="#fff3d8")
    ax.plot(x,y,color=B,lw=2.8)
    for xx in (0,.75,1.5,2.25,3,4,5,6,7,8,9,10):
        i=np.argmin(abs(x-xx))
        for dy,col,length in ((yaw[i],C,.41),(device[i],PURPLE,.59)):
            dx,ys=length*np.array([np.cos(np.deg2rad(dy)),np.sin(np.deg2rad(dy))])
            ax.annotate("",xy=(x[i]+dx,y[i]+ys),xytext=(x[i],y[i]),arrowprops=dict(arrowstyle="-|>",color=col,lw=2.1,shrinkA=0))
        ax.scatter([x[i]],[y[i]],s=20,color=K,zorder=5)
    for mark in (0,3,7,10):ax.text(mark,.215,str(mark)+" m",ha="center",color=G,weight="bold")
    for xx,s in ((1.5,"自由段　提前转向"),(5,"强制区　设备朝向 −90°"),(8.5,"自由段　保留当前姿态")):
        ax.text(xx,.44,s,ha="center",color=K if xx!=5 else "#946113",weight="bold",fontsize=11)
    ax.text(.0,-.68,"车头",weight="bold",color=C)
    ax.text(.58,-.68,"设备轴",weight="bold",color=PURPLE)
    ax.text(1.36,-.68,"车体中心轨迹",weight="bold",color=B)
    ax.text(10.1,-.68,"俯视方向示意　箭头长度不代表外形",ha="right",fontsize=9,color=G)
    ax=fig.add_subplot(grid[1,0])
    ax.axvspan(3,7,color="#fff3d8")
    ax.plot(x,yaw,color=C,label="车头")
    ax.plot(x,device,color=PURPLE,label="设备轴")
    ax.plot([3,7],[-90,-90],color=A,ls="--",lw=1.5,label="指定角度")
    ax.set(xlim=(-.05,10.08),ylim=(-130,38),xlabel="沿原线位置 / m",ylabel="世界系朝向 / °",yticks=[-115,-90,-45,0,25],xticks=[0,1,2,3,4,5,6,7,8,9,10])
    ax.set_title("A　沿程朝向",loc="left",pad=12)
    ax.legend(loc="upper right",ncol=3,fontsize=9,handlelength=1.6)
    ax=fig.add_subplot(grid[1,1])
    mask=(tt>=a["start_s"])&(tt<=a["end_s"])
    ax.plot(x[mask],device[mask]+90,color=PURPLE,lw=1.1)
    ax.axhline(0,lw=.85,color=G)
    ix=np.argmin(abs(tt-a["peak_s"]))
    ax.scatter(x[ix],device[ix]+90,color=PURPLE,s=28,zorder=5)
    ax.set(xlim=(3,7),ylim=(-.10,.10),xlabel="沿原线位置 / m",ylabel="设备轴偏差 / °",xticks=range(3,8))
    ax.set_title("B　强制区角差放大",loc="left",pad=12)
    ax.text(.96,.9,f'峰值 {a["peak_deg"]:.3f}°   /   容差 3°',transform=ax.transAxes,ha="right",color=PURPLE,weight="bold",fontsize=10)
    finish(fig,OUT,"device")

def stall():
    stem="P10_1024120__sweep_unknown__1026503__"
    fig=page("把转向移至更长的自由段，保留所有强制朝向",
        "同一条折线、同一初态和 1.7 m 有效测距。竖带标出 56 mm 短段，仅自由段的航向、速度参考有变化。",
        "P10_1024120   ·   初态 1026503   ·   左侧为规划量，右侧为实际执行。超时后曲线停止，原始记录未补帧。四轮数据来自仿真关节状态。",7.95)
    g=fig.add_gridspec(2,2,left=.089,right=.966,top=.777,bottom=.136,hspace=.54,wspace=.23)
    aa,ab,ac,ad=[fig.add_subplot(g[r,c]) for r,c in ((0,0),(0,1),(1,0),(1,1))]
    for suffix,label,col in (("R","原规划",B),("K17","重新分配",C)):
        sc,_,m,t=episode(stem+suffix)
        s=0.
        for i,leg in enumerate(sc["legs"]):
            length=leg["L"]
            if i==3:
                for ax in (aa,ac):ax.axvspan(s,s+length,color=A,alpha=.25,lw=0)
            if leg["hard"] and suffix=="R":
                for ax in (aa,ac):ax.axvspan(s,s+length,color=PALE,lw=0)
            poses,f,_,_=samples(leg,.003)
            aa.plot(s+length*f,np.degrees(poses[:,2]),c=col,label=label if not i else None)
            if length:
                caps=np.minimum(np.array(leg["speed"]),min(.33,leg["comfort_mps"]) if abs(leg["theta1"]-leg["theta0"])>1.e-8 else .33)
                ac.plot(s+length*np.linspace(0,1,len(caps)),caps*1000,c=col)
            s+=length
        f=fields(t)
        tt=f["time"]
        ab.plot(tt,np.linalg.norm(t["qpos_qvel"][:,15:17],axis=1),color=col,lw=1.35)
        ad.plot(tt,np.degrees(t["wheels"][:,0,0]),color=col,lw=1.35)
        for ax in (ab,ad):ax.axvline(tt[-1],color=col,lw=1,ls=":")
    aa.set_title("A　规划航向与指定区间",loc="left",pad=11)
    aa.legend(loc="lower left",fontsize=9)
    aa.set(xlabel="有序累计里程 / m",ylabel="车头参考 / °")
    aa.text(.97,.92,"灰带为强制区",ha="right",color=G,transform=aa.transAxes,fontsize=9)
    ab.set(xlabel="时间 / s",ylabel="平移速度 / (m/s)",xlim=(0,26.8),ylim=(-.015,.42))
    ab.set_title("B　车体运动速度",loc="left",pad=11)
    ab.text(.98,.92,"24.66 s 超时    /    25.78 s 通过",ha="right",transform=ab.transAxes,color=K,fontsize=9)
    ac.set_yscale("log")
    ac.set(xlabel="有序累计里程 / m",ylabel="规划速度上限 / (mm/s)",ylim=(.6,510))
    ac.set_title("C　速度约束沿程变化",loc="left",pad=11)
    ac.text(.96,.11,"自由区最低上限   0.97 → 48.70 mm/s",ha="right",transform=ac.transAxes,color=K,fontsize=9.6)
    ad.set(xlabel="时间 / s",ylabel="左前轮转角 / °",xlim=(0,26.8),ylim=(-110,110))
    ad.set_title("D　前轮在低速停滞时反复调向",loc="left",pad=11)
    finish(fig,OUT,"stall")

def echo():
    base="P9__rolling__1026301__"
    fig=page("一圈测距分时采集，时间补偿改变了停车结果",
         "同一条 P9 复合路线　 /　 控制周期 20 ms　 /　 扫描周期 100 ms　 /　 以首束采集时刻计算观测年龄",
         "P9   ·   初态 1026301   ·   上图显示仍在控制时的扫描年龄。停稳按原始判据连续低于 0.018 m/s 和 0.035 rad/s，交权还要求末帧无控制权且进入 idle。",7.3)
    g=fig.add_gridspec(2,1,left=.091,right=.968,top=.777,bottom=.143,hspace=.54,height_ratios=(1,1.15))
    ax=fig.add_subplot(g[0])
    bx=fig.add_subplot(g[1])
    for variant,color,label in (("R",C,"按逐束时刻补偿"),("U",B,"整帧按同一时刻处理")):
        sc,_,m,t=episode(base+variant)
        w=t["wall_log"]
        t0=w[:,0]*.02
        age=(w[:,0]-w[:,13])*20.
        if variant=="U":
            trigger=m["abort_at_s"]
            record=details(m,t,sc,trigger,m["abort_reason"])
            end=m["elapsed_s"]
            steady=trigger+.001*record["stable_ms"]
            mask=t0<=trigger+1.e-8
        else:mask=t0>=0
        ax.step(t0[mask],age[mask],where="post",color=color,ls="--" if variant=="U" else "-",label=label,lw=1.7)
        tt=t["trace"][:,0]
        speed=np.linalg.norm(t["qpos_qvel"][:,15:17],axis=1)
        bx.plot(tt,speed,c=color,label=label,lw=2)
    ax.set_title("A　最后一帧有效扫描的年龄",loc="left",pad=11)
    ax.set(xlim=(17.35,18.11),ylim=(79,256),ylabel="观测年龄 / ms",xlabel="时间 / s")
    ax.legend(fontsize=9,loc="upper left",ncol=2)
    ax.axhline(200,color=RED,ls=":",lw=1.5)
    ax.scatter(trigger,220,c=RED,s=42,zorder=5)
    ax.text(trigger+.014,225,"220 ms　触发退出",color=RED,fontsize=10)
    bx.set_title("B　车体停稳与控制权释放",loc="left",pad=11)
    bx.set(xlim=(16.8,23.3),ylim=(-.03,.447),ylabel="平移速度 / (m/s)",xlabel="时间 / s")
    bx.axvspan(trigger,end,color="#f8e2cb",alpha=.46)
    for instant,y,name,color in ((trigger,.40,"发出零指令",RED),(steady,.32,"持续停稳",B),(end,.40,"交权确认",K)):
        bx.axvline(instant,ls=":",color=color,lw=1.35)
        bx.text(instant+.045,y,f"{instant:.2f} s  {name}",color=color,fontsize=9.6,va="center")
    bx.text(20.3,.402,f'退出后最大位移  {record["post_trigger_mm"]:.1f} mm',color=G,ha="center")
    finish(fig,OUT,"echo")

def sight():
    tag="P10_1024102__sweep_unknown__1026501__R"
    j=registered()[tag]
    sc,_,m,t=episode(tag)
    event=next(u for u in read(W/"evidence/library/same_motion.csv") if u["tag"]==tag and abs(float(u["change"])-2.4)<1.e-8)
    original=t["ray_units"]
    extra=cast(sc,j,t,original,2.4)
    i=round(event["before_stamp_s"]/.02)
    n=int(np.nonzero(t["ray_tick"]==i)[0][0])
    poses=np.vstack([series(t)[1][0],t["trace"][:,2:5]])[i:i+6]
    origins,dirs=projection(poses,phases(j["direction"]),Scan(**j["sensor"]))
    fig=page("开阔位置也会因缺少墙面观测而停车",
         f'同一时刻、轨迹、姿态和缺测随机数。触发退出时真实净空为 {event["gap_at_stop_mm"]:.0f} mm，全程最小净空为 {event["episode_min_gap_mm"]:.0f} mm。',
         "仅重算原始运动下可获得的回波。橙色为原回波，绿色为额外回波。虚线圆以首束为中心，散点由逐束真实位置重建。控制与验收不使用这些真实位置。",7.45)
    gg=fig.add_gridspec(1,2,left=.082,right=.968,top=.77,bottom=.134,wspace=.17)
    for k,(dist,u) in enumerate(((1.7,original[n]),(2.4,extra[n]))):
        a=fig.add_subplot(gg[k])
        a.set_aspect("equal")
        p=origins[0]
        a.add_collection(LineCollection(fixture(sc).segments,colors="#98aab1",linewidths=4))
        xy=poses[0,:2]
        a.add_patch(Circle(p,dist,fill=False,ls="--",ec=G,lw=1.1))
        a.plot(*t["trace"][:i,2:4].T,c=B,lw=1.2)
        a.scatter(*xy,c=K,s=60,zorder=5)
        a.scatter(*p,c=C,s=30,zorder=6)
        q=origins+dirs*(u*.002)[:,None]
        for mask,color in ((original[n]!=0,A),((u!=0)&(original[n]==0),C)):
            a.scatter(*q[mask].T,color=color,s=10,zorder=4,linewidth=0)
        a.set(xlim=(p[0]-2.68,p[0]+2.68),ylim=(p[1]-2.68,p[1]+2.68),xlabel="地图 X / m",ylabel="地图 Y / m")
        a.set_title(("A　1.7 m 测距，墙面依据不足","B　2.4 m 假设，同一时刻可匹配")[k],loc="left",pad=11)
        number=event[("before_sectors","after_sectors")[k]]
        a.text(.96,.948,f'{np.count_nonzero(u)} 束　·　{number} 个方向扇区',ha="right",transform=a.transAxes,weight="bold",color=(A,C)[k],bbox=dict(facecolor="white",edgecolor="none",alpha=.91))
    finish(fig,OUT,"range")

def totals():
    home=W/"qualification"/"evidence"
    groups={(r["group"],r["method"]):r for r in read(home/"groups.csv")}
    contrast={(r["group"],r["variant"],r["metric"]):r for r in read(home/"paired.csv")}
    fig=page("增加有效测距与平滑控制的收益各有边界",
        "左图保留所有试次。右图只比较相同 3.4 米量程、两侧都成功的配对，正值表示指标增大。",
        "点为均值差，线为 10,000 次配对重采样的 95% 区间。随机折线按路线与共同初态重采样。140 ms 组触发超龄保护，仍记为失败。",h=7.05)
    grid=fig.add_gridspec(1,2,left=.127,right=.965,bottom=.19,top=.735,width_ratios=(1.,.95),wspace=.46)
    a=fig.add_subplot(grid[0])
    a.set_title("任务通过率与分母",loc="left",pad=47)
    cats=[("look_right","设备朝右"),("joint_drive","组合扰动"),("fresh_axis","新折线"),("late_sweep","首束 140 ms")]
    ticks=np.arange(4)[::-1]*1.12
    for i,(method,col,short) in enumerate((("V17",B,"1.7 m"),("V34",C,"3.4 m"),("L34",PURPLE,"3.4 m 平滑"))):
        r=[groups[g,method] for g,_ in cats]
        ratios=np.array([100*x["passed"]/x["n"] for x in r])
        y=ticks+.27*(1-i)
        a.barh(y,ratios,height=.202,color=col,alpha=.93,label=method+"  "+short)
        for yy,x,pct in zip(y,r,ratios):
            a.text(pct+2,yy,f'{x["passed"]}/{x["n"]}',va="center",fontsize=9.0,color=col,weight="bold")
            if not pct:a.plot([0],[yy],"|",ms=9,color=col,mew=2)
    a.set(yticks=ticks,yticklabels=[x[1] for x in cats],xticks=(0,25,50,75,100),xlabel="成功率  /  %",xlim=(0,126))
    a.yaxis.grid(False)
    a.legend(loc="lower left",bbox_to_anchor=(-.02,1.01),ncol=3,fontsize=8.25,handlelength=1.,columnspacing=1.,borderaxespad=0)
    b=fig.add_subplot(grid[1])
    b.set_title("平滑 L34 相对 V34 的变化",loc="left",pad=47)
    metrics=[("jerk_rms_m_s3","加加速度"),("steering_total_deg","转向总量"),("slip_mean_m_s","侧滑"),("no_motion_s","近静止时间"),("elapsed_s","任务耗时")]
    yy=np.arange(len(metrics))[::-1]
    b.axvline(0,color=K,lw=1,alpha=.72)
    for k,(group,col,lab) in enumerate((("fresh_axis",C,"新折线  150 对"),("joint_drive",A,"组合扰动  75 对"))):
        for i,(key,_) in enumerate(metrics):
            x=contrast[group,"L34",key]
            assert x["source"]=="V34" and x["paired_pass"]==(150 if k==0 else 75)
            val,lo,hi=(x[s]/x["mean_source"]*100 for s in ("delta","low","high"))
            b.errorbar(val,yy[i]+.14*(1-2*k),xerr=[[val-lo],[hi-val]],color=col,fmt="o",markersize=6,capsize=4,lw=1.55,label=None if i else lab)
    b.set(yticks=yy,yticklabels=[x[1] for x in metrics],ylim=(-.52,4.55),xlim=(-17,26),xticks=(-15,-10,-5,0,5,10,15,20,25),xlabel="差值占基准均值的比例  /  %")
    b.yaxis.grid(False)
    b.legend(loc="lower left",bbox_to_anchor=(0,1.01),ncol=2,fontsize=9,borderaxespad=0)
    fig.text(.585,.096,"同一指标的差值及区间按实测基准均值统一换算。",color=G,fontsize=9)
    finish(fig,OUT,"results")

def coast():
    from geometry import separations
    rows=read(W/"lost_signal"/"evidence"/"braking.csv")
    assert len(rows)==75
    x=max(rows,key=lambda r:r["max_displacement_mm"])
    sc,_,m,t=episode(x["tag"])
    when=x["fault_time_s"]
    lag=x["detection_ms"]/1000
    still=x["stable_ms"]/1000
    tt,q=series(t)
    cut=round(when*1000)
    sub=slice(cut,cut+810)
    tc=tt[sub]-when
    delta=np.linalg.norm(q[sub,:2]-q[cut,:2],axis=1)*1000
    gap=np.minimum(*separations(q[sub],sc["world"]))*1000
    f=fields(t)
    vt=f["time"]-when
    speed=np.linalg.norm(t["qpos_qvel"][:,15:17],axis=1)
    fig=page("回波中断后，车心位移与净空损失不同",
       "左侧显示最大位移试次的前 0.8 秒，标注全程峰值。右侧按 5 组初态及 3 个断流时刻分别绘制。",
       f"V17   /   {x['scene']}   /   初态 {x['seed']}　　断流至确认交权 {x['handover_from_onset_s']:.2f} s。净空按 1 ms 仿真位姿重算矩形车身及四轮转向包络，未修改原保护。",h=7.55)
    grid=fig.add_gridspec(2,2,left=.09,right=.961,top=.746,bottom=.148,width_ratios=[1.32,1],height_ratios=[1,1.24],wspace=.35,hspace=.35)
    a=fig.add_subplot(grid[0,0])
    b=fig.add_subplot(grid[1,0])
    c=fig.add_subplot(grid[:,1])
    a.set_title(f"第 {when:.2f} 秒断流，{lag*1000:.0f} ms 后请求退出",loc="left",pad=15)
    a.plot(vt,speed,color=B,lw=2.4)
    a.set(ylabel="车速  /  (m/s)",ylim=(-.02,.395))
    a.text(lag+.012,.050,"请求退出",color=RED,fontsize=9)
    a.text(still+.012,.265,"持续停稳",color=C,fontsize=9)
    a.set_xticklabels([])
    for h in (a,b):
        h.axvline(lag,color=RED,lw=1.25,ls="--")
        h.axvline(still,color=C,lw=1.25,ls="--")
        h.set(xlim=(0,.80))
        h.axvspan(0,lag,color="#fcf1de",zorder=-1)
    b.plot(tc,delta,color=B,lw=2.45,label="车心相对断流点的位移")
    b.plot(tc,gap[0]-gap,color=A,lw=2.45,label="净空下降量")
    b.set(xlabel="断流后经过的时间  /  s",ylabel="距离  /  mm",ylim=(-6,169))
    b.legend(loc="upper left",fontsize=8.8)
    for value,col in ((x["max_displacement_mm"],B),(x["clearance_loss_mm"],A)):
        b.text(.765,value+5,f"{value:.1f} mm",ha="right",color=col,weight="bold",fontsize=9)
    c.set_title("同一初态重复三个断流时刻",loc="left",pad=15)
    c.set(xlim=(-4,152),ylim=(-3,97),xlabel="断流后的车心最大位移  /  mm",ylabel="断流后的最大净空损失  /  mm")
    c.plot([0,95],[0,95],ls=":",lw=1.2,color=G)
    for task,label,col,marker in (("DeviceRight","设备朝右",B,"o"),("P4","多折线",A,"s"),("P7","窄路入口",C,"^"),("T7A","窄直角",PURPLE,"D"),("P8","原地掉头",RED,"P")):
        rr=[z for z in rows if z["scene"]==task]
        c.scatter([z["max_displacement_mm"] for z in rr],[z["clearance_loss_mm"] for z in rr],
            marker=marker,color=col,edgecolors="white",linewidths=.5,s=44,zorder=4,alpha=.85,label=label)
    c.legend(loc="upper left",fontsize=9,frameon=True,facecolor="white",edgecolor="none")
    c.text(146,86,"每个场景 15 次",fontsize=9,ha="right",color=G)
    finish(fig,OUT,"coast")

def shared():
    """Device angle in the original marked coordinate system, not a controller diagnostic."""
    arms=[("V17","两处均用标称角",G),("Z17","只校准定位",B),("X17","定位与任务共用标定",C)]
    fig=page("同一台雷达的安装角同时影响定位和指定朝向",
        "向东行驶 10 m，3～7 m 区间要求设备朝南　 /　 标称安装 +25°，仿真实际 +22°　 /　 同一初态 1105201",
        "误差按真实设备朝向减去指定方向计算。原验收与设备方向均须通过。未标定时两个误差可能互相抵消，设备轴接近目标仍可能不满足原车头要求。",7.65)
    grid=fig.add_gridspec(2,3,left=.086,right=.961,bottom=.16,top=.765,hspace=.70,wspace=.39,height_ratios=(.96,1.04))
    for i,(m,desc,col) in enumerate(arms):
        sc,rec,z,t=episode("DeviceRight__same_m3__1105201__"+m)
        _,xyz=series(t)
        x=xyz[:,0]
        yaw=np.degrees(xyz[:,2])
        a=fig.add_subplot(grid[0,i])
        a.set_title(m+"   "+desc,loc="left",color=col,weight="bold",fontsize=11.5,pad=11)
        a.set(xlim=(0,10),ylim=(-132,13),xticks=[0,3,7,10],yticks=[0,-45,-90,-115])
        a.axvspan(3,7,color="#fff1d4")
        a.plot([3,7],[-90,-90],"--",color=A,lw=1.5)
        a.plot(x,yaw,color=col,lw=1.9)
        a.plot(x,yaw+22,color=PURPLE,lw=1.65)
        a.text(4.85,-23,"设备轴",color=PURPLE,weight="bold",fontsize=9,ha="center")
        a.text(4.85,-48,"车头",color=col,weight="bold",fontsize=9,ha="center")
        if i==0:a.set_ylabel("地图朝向 / °")
        a.set_xlabel("实际向东位置 / m")
        b=fig.add_subplot(grid[1,i])
        b.set(xlim=(3,7),ylim=(-3.7,3.7),xticks=[3,4,5,6,7],yticks=[-3,0,3])
        for line in [-3,3]:b.axhline(line,ls="--",color=RED,lw=1.1)
        b.axhspan(-3,3,color="#edf6f3")
        ids=(x>=3.)&(x<=7.)
        b.plot(x[ids],(yaw[ids]+22+90+180)%360-180,lw=1.65,color=PURPLE)
        b.set_xlabel("强制区位置 / m")
        if i==0:b.set_ylabel("设备方向误差 / °")
        b.set_title(f'设备峰值  {z["device_peak_deg"]:.3f}°',loc="left",fontsize=11.2,color=K,pad=8)
        verdict="通过" if z["ok"] else "设备方向超差" if z["failure"]=="device_axis" else "原车头验收失败"
        b.text(5,1.65,verdict,color=C if z["ok"] else RED,ha="center",fontsize=10,weight="bold")
    finish(fig,OUT,"shared")

def boundary():
    from signal_preview import preview
    from guidance import check
    tag="P10_1091215__fresh_service__1092401__"
    fig=page("回波数量充足时，墙面方向仍可能失去约束",
         "保持同一条折线、安装角标定和初态，仅改变有效测距　 /　 每圈 100 ms　 /　 随机缺测 20%　 /　 测距噪声 5 mm",
         "第 3 段发生失锁。15 条通过连续性检查的弦低于原下限 16 条。计龄自首束采集开始，达到 220 ms 请求退出。3.4 m 有效测距为仿真假设。",7.5)
    g=fig.add_gridspec(2,2,width_ratios=[1.01,1.2],left=.079,right=.958,top=.756,bottom=.154,wspace=.28,hspace=.62)
    a=fig.add_subplot(g[:,0])
    b=fig.add_subplot(g[0,1])
    c=fig.add_subplot(g[1,1])
    for i,(m,name,col) in enumerate((("Z17","1.7 m",B),("Z34","3.4 m",C))):
        sc,rec,z,t=episode(tag+m)
        recipe=rec["signal_recipe"]
        if not i:
            marker=preview(sc,recipe["extrinsic"],recipe["sensor"])
            assert not check(sc,recipe["extrinsic"])["alerts"]
            paths=np.array(sc["raw_xy"])
            for wall in sc["world"]["walls"]:
                x0,y0,x1,y1=wall["rect"]
                a.fill([x0,x1,x1,x0],[y0,y0,y1,y1],color="#dfe7e8",lw=.4,edgecolor="#b8c9cd")
            a.plot(*paths.T,"o--",ms=5,color=K,lw=1.2,label="原始点击点",zorder=5)
            for k,w in enumerate(marker["alerts"]):
                a.add_patch(Circle(w["weak_xy"],.165,facecolor="#f9cc8c",edgecolor=A,lw=1.7,alpha=.8,
                                  label="带缺测的静态预警" if not k else None))
            sel=int(round(z["abort_at_s"]/.02))-1
            lost=t["trace"][sel,2:4]
            a.scatter(*lost,s=90,color=RED,marker="X",edgecolor="white",zorder=9,label="失锁退出")
        p=t["trace"][:,2:4]
        a.plot(*p.T,color=col,lw=2.7 if not i else 1.5,label=name+" 轨迹",zorder=4-i)
        v=t["sweep_coverage"]
        time=v[:,0]*.02
        keep=(time>=12.55)&(time<=13.605)
        stamps=v[:,0].astype(int)[keep]
        b.plot(time[keep],v[keep,3],"o-",ms=4,color=col,label=name)
        c.plot(time[keep],t["continuity"][stamps,1],"o-",ms=4,color=col)
    a.set_title("静态预警与实际退出位置",loc="left",color=K,weight="bold",fontsize=11.4,pad=9)
    a.set_aspect("equal")
    a.set(xlabel="地图 X / m",ylabel="地图 Y / m")
    a.legend(loc="best",fontsize=8.8,ncol=2,facecolor="white",frameon=True,framealpha=.94,edgecolor="none")
    b.set_title("校正后有效回波 / 束",loc="left",color=K,weight="bold",fontsize=11.4,pad=9)
    b.legend(loc="upper left",fontsize=9,ncol=2,frameon=True,facecolor="white",edgecolor="none")
    c.set_title("满足连续性检查的弦 / 条",loc="left",color=K,weight="bold",fontsize=11.4,pad=9)
    c.axhline(16.,ls="--",color=RED,lw=1.4)
    c.annotate("15 条",(13.6,15.),xytext=(13.45,46.),color=RED,weight="bold",arrowprops=dict(arrowstyle="->",color=RED))
    for ax in (b,c):
        ax.set(xlim=(12.57,13.67),xlabel="收到扫描的时刻 / s")
        ax.set_ylim(bottom=0,top=1.26*ax.get_ylim()[1])
    finish(fig,OUT,"boundary")

def comparison():
    lib=W/"evidence/library"
    rows=read(lib/"library.csv")
    effects=read(lib/"paired.csv")
    labels={"V17":"标称角","Z17":"仅定位标定","X17":"共用标定","Z34":"仅定位 · 3.4 m","X34":"共用 · 3.4 m"}
    fig=page("安装角换算与有效测距对任务通过率的影响",
        "每组 30 条新折线 × 5 个配对初态　 /　 定位坐标偏转、安装角偏差、反馈噪声、执行延迟、低摩擦和缺测同时存在",
        "仅比较同一组内的配对试次。两组路线不同。误差线为 10 000 次配对重采样区间，标定耗时另计。3.4 m 是可用回波上限的仿真假设。",7.7)
    grid=fig.add_gridspec(2,2,left=.165,right=.93,top=.774,bottom=.162,hspace=.62,wspace=.58,width_ratios=(1.3,1))
    for i,(group,methods,name,contrasts) in enumerate((
       ("fresh_common",("V17","Z17","X17","X34"),"同一台雷达",(("Z17","X17"),("X17","X34"))),
       ("fresh_service",("V17","Z17","Z34"),"独立巡检设备",(("V17","Z17"),("Z17","Z34"))))):
        a=fig.add_subplot(grid[i,0])
        a.set_title(name+"   /   通过率",loc="left",color=K,weight="bold",fontsize=11.5,pad=11)
        for k,m in enumerate(methods):
            group_rows=[r for r in rows if r["method"]==m and r["profile"]==group]
            assert len(group_rows)==150
            success=sum(v["ok"] for v in group_rows)
            value=success/1.5
            a.barh(k,100,color="#eff3f4",height=.53)
            a.barh(k,value,color=(C if m.endswith("34") else B if m!="V17" else G),height=.53)
            a.text(103,k,f"{success} / 150",va="center",weight="bold",fontsize=9,color=K)
        a.set(xticks=(0,25,50,75,100),xticklabels=["0","25","50","75","100%"],xlim=(0,124),
              yticks=list(range(len(methods))),yticklabels=[m+"   "+labels[m] for m in methods])
        a.invert_yaxis()
        b=fig.add_subplot(grid[i,1])
        b.set_title("配对通过率差   /   百分点",loc="left",color=K,weight="bold",fontsize=11.5,pad=11)
        b.axvline(0,color=G,lw=1.,ls="--")
        b.set(xlim=(-10,107),ylim=(-.4,1.65),xticks=(0,25,50,75,100),yticks=[1,0],
              yticklabels=[left+" → "+right for left,right in contrasts])
        for n,(l,h) in enumerate(contrasts):
            v,=[v for v in effects if v["metric"]=="success_pp" and v["group"]==group and v["source"]==l and v["variant"]==h]
            u,lo,hi=v["delta"],v["low"],v["high"]
            b.plot([lo,hi],[1-n]*2,color=C,lw=3.)
            b.scatter([u],[1-n],s=48,color=C,edgecolors="white",zorder=4)
            b.text(np.clip(u,29,70),1.26-n,f"{u:+.1f}    [{lo:+.1f}, {hi:+.1f}]",ha="center",fontsize=9.4,color=K)
    finish(fig,OUT,"comparison")


def neighbor():
    from phase_scan import PhaseMap
    from surface import SurfaceMap
    from wall_run import local_map
    from walls import BEAM,DEG
    from sweep import phases,corrected_points,bin_first,STEPS
    tag="P10_1103400__fresh_common__1105104__"
    sc,meta,z,t=episode(tag+"X17P")
    original=episode(tag+"X17")[3]
    k=345
    r=t["wall_log"]
    stamp=int(r[k,12])
    assert stamp==340
    ray=dict(zip(t["ray_tick"],t["ray_units"]))[stamp]
    np.testing.assert_array_equal(ray,dict(zip(original["ray_tick"],original["ray_units"]))[stamp])
    bounds=meta["signal_recipe"]
    ext=bounds["extrinsic"]
    offset=complex(ext["x"],ext["y"])
    angle=ext["yaw"]*DEG
    bins=bin_first(corrected_points(ray,r[stamp:stamp+STEPS+1,5:8],phases(bounds["direction"]),angle,offset))
    points=BEAM*.002*bins
    ok=bins>0
    pos=complex(*r[stamp,9:11])
    fixed=SurfaceMap(local_map(sc))
    alt=PhaseMap(local_map(sc))
    for unit in (fixed,alt):unit.infer(.002*bins,pos,r[stamp,11],angle,offset)
    assert fixed.counts[0][1]==15 and alt.counts[0][1]==43
    fig=page("同一帧 209 束回波，固定抽样与邻束取样的结果不同",
      "有效范围均为 1.7 m　 /　 首束采集于 6.80 s，整帧于 6.90 s 送达　 /　 每个方向和跨度最多计一次",
      "绿点为运动补偿后的回波。每条替换线段的两端和中点一起平移一个角度格，仍须通过连续性、扇区和已知墙面检查。",7.6)
    gs=fig.add_gridspec(2,2,left=.091,right=.955,top=.763,bottom=.14,width_ratios=[1.,1.14],wspace=.32,hspace=.65)
    a=fig.add_subplot(gs[:,0])
    from matplotlib.patches import Wedge
    for sector in range(0,360,30):
        a.add_patch(Wedge((0,0),1.7,sector,sector+30,facecolor="#F4F9FA" if sector%60==0 else "#E7F1F1",edgecolor="white"))
    a.scatter(points[ok].real,points[ok].imag,s=9,color=C,zorder=3)
    a.scatter(0,0,color=K,s=35,zorder=4)
    a.annotate("雷达",(0.,0.),xytext=(.13,.11),color=K,fontsize=10)
    a.set(xlim=(-1.86,1.86),ylim=(-1.86,1.86),xlabel="首束坐标系 x / m",ylabel="首束坐标系 y / m",aspect="equal")
    a.set_title("同帧回波与 30° 方向分区",loc="left",fontsize=12,pad=11,weight="bold")
    b=fig.add_subplot(gs[0,1])
    b.set_title("连续性检查后的可用弦数",loc="left",fontsize=12,pad=10,weight="bold")
    for i,(name,count,color) in enumerate([("固定",15,B),("邻束",43,C)]):
        b.barh(1-i,count,height=.43,color=color)
        b.text(count+.65,1-i,str(count),va="center",fontsize=10.6,weight="bold",color=K)
    b.axvline(16,ls="--",lw=1.5,color=RED)
    b.text(17.3,1.29,"原下限 16",va="bottom",color=RED,fontsize=9.4)
    b.set(xlim=(0,50),ylim=(-.53,1.85),yticks=[0,1],yticklabels=["邻束","固定"])
    b.grid(axis="y",visible=False)
    c=fig.add_subplot(gs[1,1])
    c.set_title("该次更新后的墙面观测年龄",loc="left",fontsize=12,pad=10,weight="bold")
    for j,(q,label,color) in enumerate(((original,"固定",B),(t,"邻束",C))):
        arr=q["wall_log"]
        use=(arr[:,0]>=321)&(arr[:,0]<=(346 if not j else 365))
        c.plot(arr[use,0]*.02,(arr[use,0]-arr[use,13])*20,marker="o" if not j else None,ms=3,lw=1.8,color=color,label=label)
    c.axhline(200,color=RED,ls="--",lw=1.)
    c.annotate("失锁退出",(6.92,220),(7.04,231),fontsize=9,color=RED,arrowprops=dict(arrowstyle="-",color=RED))
    c.set(ylim=(70,267),xlim=(6.39,7.32),xlabel="仿真时间 / s",ylabel="年龄 / ms",yticks=[100,150,200,250])
    c.legend(loc="upper left",ncol=2,fontsize=8.6,frameon=False)
    finish(fig,OUT,"neighbor")

def bend():
    base="P10_1114229__fresh_phase__1116104__"
    earlier=episode(base+"X17P")
    later=episode(base+"X17C")
    assert earlier[2]["failure"]=="timeout" and not earlier[2]["released"]
    assert later[2]["ok"] and later[2]["released"]
    fig=page("利用原有拐点停转，避开短距离内的连续大角度转向",
        "同一原画、初态和 1.7 m 扫描　 /　 转向前后均按原路径验收　 /　 色带为绿色方案新增的同位转向时段",
        "蓝线在 51.88 秒超时，末帧仍有控制权。绿线于 33.22 秒通过并交权。曲线止于各自的实测末帧。轮速目标取四轮绝对值的最大值。",7.8)
    grid=fig.add_gridspec(2,2,left=.089,right=.963,bottom=.145,top=.753,hspace=.60,wspace=.25)
    ax=[fig.add_subplot(grid[i//2,i%2]) for i in range(4)]
    turn,=later[2]["turns"]
    for i,(item,name,col) in enumerate(((earlier,"边走边转",B),(later,"拐点停转",C))):
        sc,row,z,t=item
        f=fields(t)
        now=f["time"]
        deg=np.degrees(np.unwrap(f["yaw"]))
        remain=np.hypot(f["x"]-sc["raw_xy"][-1][0],f["y"]-sc["raw_xy"][-1][1])
        panels=[remain,deg,1000*np.hypot(f["guard_vx"],f["guard_vy"]),np.max(abs(t["wheels"][:,4]),axis=1)]
        for a,vals in zip(ax,panels):
            if not i:a.axvspan(turn["start_s"],turn["end_s"],color="#DFF3EC")
            a.plot(now,vals,color=col,lw=1.8 if i else 1.35,alpha=.93,label=name)
            a.scatter(now[-1],vals[-1],s=23,color=col,edgecolor="white",lw=.6,zorder=5)
            a.set(xlim=(0,53),xlabel="仿真时间 / s")
    for a,cap,unit in zip(ax,("到最终目标的直线距离","车身在地图中的朝向","保护层放行的平移请求","实际下发的轮速目标"),("距离 / m","车头角 / °","速度 / (mm/s)","转速 / rpm")):
        a.set_title(cap,loc="left",fontsize=11.3,pad=9,weight="bold")
        a.set_ylabel(unit)
    ax[0].legend(loc="upper right",frameon=False,fontsize=9.6)
    finish(fig,OUT,"bend")

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--only",nargs="+")
    args=parser.parse_args()
    print(verify())
    setup()
    from turn_figures import entry,guard,matched,reach,wheels
    from motion_figures import servo,switch,delay
    for name,fn in (("device",right),("stall",stall),("echo",echo),("range",sight),("results",totals),("coast",coast),("shared",shared),("boundary",boundary),("comparison",comparison),("neighbor",neighbor),("bend",bend),("entry",entry),("guard",guard),("matched",matched),("reach",reach),("wheels",wheels),("servo",servo),("switch",switch),("delay",delay)):
        if not args.only or name in args.only:fn()
