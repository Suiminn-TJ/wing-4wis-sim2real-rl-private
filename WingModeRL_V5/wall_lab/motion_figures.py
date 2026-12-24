"""Motion diagnostics for the user's orientation tasks. All values come from recorded physical runs."""
import csv
import numpy as np
from v5_figures import K,B,C,A,G,RED,finish
from turn_figures import panels
from render_findings import page,OUT
from qualify import W

def records(path):
    with (W/path).open(encoding="utf-8-sig",newline="") as f:return list(csv.DictReader(f))

def servo():
    base="evidence/steering/servo/"
    detail=records(base+"window.csv")
    group={g["method"]:g for g in records(base+"groups.csv")}
    changes={g["method"]:g for g in records("wheel_check/development/post_claim/groups.csv")}
    sample=lambda key:np.array([float(u[key]) if u[key] else np.nan for u in detail])
    n=sum(int(g["verified"]) for g in group.values())
    count=sum(int(r["changed_rr"]) for r in detail)
    eligible=sum(int(r["at_rest"]) for r in detail)
    assert len(detail)==224 and eligible==219 and n==225212 and not sum(int(g["bad"]) for g in group.values())
    fig=page("车身近停时，右后轮的目标在两种滚动方向间跳变",
        f"P10_1213209   /   初态 1219701   /   从 23.40 s 起连续近停 4.48 s。对其中 {eligible} 帧复算停稳和摆轮逻辑，舵角指令逐帧吻合，右后轮计算目标跳变 {count} 次。",
        f"复算仅覆盖停稳确认和摆轮分支，共 {n:,} 帧。跳变按相邻有效帧的计算目标相差超过 120° 计数。右下图仅用开发路线，零延迟只用来定位原因。",7.95)
    axes=panels(fig,["右后轮的计算目标与 SDK 舵角指令","真实舵角跟随延迟后的电机参考",
          "四轮计算目标的跳变次数   ·   每组 150 次","单独撤除一项扰动后，平均近停变化"],
          ["角度 / °","转角 / °","累计次数","近停时间差 / s"])
    from metrics import fields
    from render_findings import episode
    _,_,_,t=episode("P10_1213209__fresh_tour__1219701__X17A")
    f=fields(t)
    time=sample("t")
    rows=np.searchsorted(f["time"],time-1.e-7)
    assert np.max(abs(f["time"][rows]-time))<1.e-6
    for ax in axes[:2]:
        ax.set_xlim(23.4,27.88);ax.set_ylim(-119,154)
        ax.set_xlabel("仿真时间 / s")
        ax.set_yticks([-100,-50,0,50,100])
        ax.axhline(0,color="#b4bfc8",lw=.7)
        ax.axvspan(23.4,time[np.flatnonzero(sample("waiting"))[-1]],color="#fae9ce",alpha=.85,zorder=0,lw=0)
    a=axes[0]
    a.scatter(time,sample("computed_rr_deg"),s=7,c=RED,label="按转发指令反算",linewidths=0,zorder=3)
    a.plot(time,sample("issued_rr_deg"),color=B,lw=1.8,label="SDK 下发")
    axes[1].plot(time,np.degrees(t["wheels"][rows,5,3]),c=B,lw=1.35,label="延迟后的参考")
    axes[1].plot(time,sample("sensed_rr_deg"),c=C,lw=1.7,label="实测轮角")
    for ax in axes[:2]:ax.legend(frameon=False,loc="upper right",ncol=2,fontsize=8.4,borderaxespad=.2)
    x=np.arange(4,dtype=float)
    for k,(code,name,c) in enumerate((("V5-ENTRY","精确位姿",B),("X17A","组合扰动",C))):
        h=np.array([int(group[code][a]) for a in ("FL","FR","RL","RR")])
        b=axes[2].bar(x+.18*(2*k-1),h,.34,color=c,label=name)
        axes[2].bar_label(b,padding=2,fontsize=8.2,color=K)
    axes[2].set_xticks(x,("左前 FL","右前 FR","左后 RL","右后 RR"))
    axes[2].set_ylim(0,1180)
    axes[2].legend(frameon=False,loc="upper left",ncol=2,fontsize=8.5)
    keys=("steer_now","pose_now","position_clean","angle_clean","drive_now","rpm_clean")
    d=np.array([float(changes[a]["delta_no_motion_s"]) for a in keys])
    assert all(int(changes[k]["both"])==7 for k in keys)
    bars=axes[3].bar(np.arange(len(d)),d,color=[C if z<0 else G for z in d],width=.63)
    axes[3].axhline(0,lw=.8,color=K)
    axes[3].bar_label(bars,fmt="%+.2f",padding=3,fontsize=8.6,color=K)
    axes[3].set_xticks(range(len(d)),("转向\n延迟","定位\n延迟","位置\n误差","舵角\n噪声","驱动\n延迟","轮速\n噪声"),fontsize=8.3)
    axes[3].set_ylim(-14.6,5.6)
    axes[3].text(.97,.13,"每项 9 对初态，取双方通过的 7 对",transform=axes[3].transAxes,ha="right",color=G,fontsize=8.3)
    finish(fig,OUT,"servo")

def switch():
    base="mode_check/evidence/"
    events=records(base+"forks.csv")
    old=records(base+"fork_groups.csv")
    rows=records(base+"groups.csv")
    label={"V5-ENTRY":"全向","ENTRY-OPT":"规则优化","ENTRY-EQUAL":"等速优化","ENTRY-RL":"PPO"}
    palette={"V5-ENTRY":K,"ENTRY-OPT":B,"ENTRY-EQUAL":G,"ENTRY-RL":C}
    assert len(events)==445 and sum(int(u["both_pass"]) for u in events)==438
    assert len(rows)==4 and len(old)==3
    fig=page("同一时刻保留原模态，任务完成情况如何变化",
        "先固定路线、车身朝向和初态。对每次主动换模单独重跑，保留可行的原模态至本段结束或失去资格，此后恢复原策略。",
        "D2 复合巡检   ·   30 条路线 × 5 组初态。PPO 汇总三个权重。干预事件可来自同一试次，不能相加。用时差仅计两边均通过，短时预测和全程差值的终点不同。",8.1)
    axes=panels(fig,["原始试次通过数与平均换模数","逐次干预后，哪条分支先完成",
               "局部时间预测与实测全程差值","主动换模后的平均耗时变化"],
               ["每次任务平均换模次数","共同通过的请求 / 次","节省时间 / s","节省时间 / s"])
    a=axes[0]
    bars=a.bar(range(4),[float(r["switches"]) for r in rows],color=[palette[r["method"]] for r in rows],width=.58)
    a.bar_label(bars,labels=[f'{r["passed"]} / {r["n"]} 通过' for r in rows],fontsize=8.6,padding=4,color=K)
    a.set_xticks(range(4),[label[r["method"]] for r in rows],fontsize=9)
    a.set_ylim(0,3.)
    x=np.arange(3)
    for i,(key,name,c) in enumerate((("faster","主动换模快",C),("slower","保留原模态快",B))):
        rect=axes[1].bar(x+.18*(2*i-1),[int(r[key]) for r in old],width=.32,color=c,label=name)
        axes[1].bar_label(rect,padding=2,color=K,fontsize=8.8)
    axes[1].set_ylim(0,330)
    axes[1].legend(frameon=False,fontsize=8.4,ncol=2,loc="upper left")
    group=[label[g["method"]] for g in old]
    axes[1].set_xticks(x,[f"{m}  ·  持平 {int(g['both_pass'])-int(g['faster'])-int(g['slower'])}" for m,g in zip(group,old)],fontsize=8.5)
    a=axes[2]
    a.axhline(0,color=K,lw=.85);a.axvline(0,color=G,lw=.7,ls=":")
    for k in reversed(old):
        method=k["method"]
        values=[(float(r["predicted_gain_s"]),float(r["realized_gain_s"])) for r in events
               if r["method"].startswith(method) and int(r["both_pass"])]
        a.scatter(*zip(*values),color=palette[method],alpha=.65,s=13,linewidth=0,label=label[method])
    a.set_xlabel("短时预测节省量 / s")
    a.set_ylim(-3.,2.25)
    a.legend(ncol=3,loc="upper left",frameon=False,fontsize=8.2)
    a=axes[3]
    for i,(key,c,name) in enumerate((("predicted_gain_s",G,"局部预测"),("realized_gain_s",B,"全程实测"))):
        bars=a.bar(x+.18*(2*i-1),[float(r[key]) for r in old],.32,color=c,label=name)
        a.bar_label(bars,fmt="%+.2f",padding=3,fontsize=8.5,color=K)
    a.set_xticks(x,[m+"  ·  损失 "+str(g["lost"])+" 次" for m,g in zip(group,old)],fontsize=8.3)
    a.axhline(0,color=K,lw=.8);a.set_ylim(-1.05,1.93)
    a.legend(ncol=2,loc="upper right",fontsize=8.4,frameon=False)
    finish(fig,OUT,"switch")

def delay():
    from compare import read
    base=W/"wheel_check"/"delay"/"evidence"
    rows=read(base/"groups.csv")
    intervals=read(base/"paired.csv")
    assert len(rows)==49 and sum(r["n"] for r in rows)==385
    x=np.arange(0,121,20)
    def series(scene,control):
        return [e for e in rows if e["scene"]==scene and e["method"]==control]
    fig=page("转向延迟对普通姿态任务和复杂巡检的影响不同",
       "仅改变转向指令的传输延迟。P1、P3、P5 与设备向右看各 10 个初态。巡检路线各 5 个初态。60 ms 为原组合扰动设置，竖线标出该条件。",
       "左上区间按初态配对重采样 10,000 次。右上为通过任务的近停。下排保留全部失败，目标跳变按四轮分别计数。七档仿真点无法确定实车延迟上限。",8.15)
    a,b,c,e=panels(fig,["基础任务   ·   相对 60 ms 的平均时间差","设备向右看与巡检 1213001   ·   全部通过",
        "巡检 1213209   ·   完成任务的初态数量","巡检 1213209   ·   相邻复算目标跳变超过 120°"],
        ["时间差 / s","平均近停 / s","通过数 / 5","每次任务的跳变次数"])
    for ax in (a,b,c,e):
        ax.set_xlabel("转向传输延迟 / ms")
        ax.set_xticks(x)
        ax.set_xlim(-4,124)
        ax.axvline(60,ls="--",lw=1,c="#9aaeb5",zorder=0)
    for scene,name,color,symbol in (("P3","P3 世界轴固定",B,"o"),("P1","P1 中段向右",C,"s"),("P5","P5 同向折返",A,"^")):
        records=[r for r in intervals if r["scene"]==scene and r["metric"]=="elapsed_s"]
        assert all(r["included"]==10 and r["valid_draws"]==10000 for r in records)
        a.plot(x,[r["delta"] for r in records],lw=1.65,c=color,marker=symbol,label=name,ms=4.8)
        a.fill_between(x,[r["low"] for r in records],[r["high"] for r in records],alpha=.13,color=color,lw=0)
    a.set_ylim(-1.04,1.19)
    for scene,method,name,color,marker in (("DeviceRight","X17M","设备向右看",C,"o"),("P10_1213001","X17A","巡检 1213001",B,"s")):
        group=series(scene,method)
        assert all(r["passed"]==r["n"] for r in group)
        b.plot(x,[r["mean_no_motion_s"] for r in group],label=name,c=color,lw=1.85,marker=marker,ms=5)
    b.set_ylim(0,55)
    for method,name,color,marker in (("X17A","进点定向 A",B,"s"),("X17W","转身调度 W",C,"o")):
        group=series("P10_1213209",method)
        assert all(r["n"]==5 for r in group)
        for ax,key in ((c,"passed"),(e,"mean_servo_changes")):
            ax.plot(x,[r[key] for r in group],label=name,ms=5,lw=1.85,c=color,marker=marker)
    c.set_yticks(np.arange(6));c.set_ylim(-.35,5.25)
    e.set_ylim(0,89)
    for ax in (a,b,c,e):
        ax.legend(loc="upper left",ncol=1 if ax is a else 2,frameon=False,fontsize=8.1,
                  columnspacing=1.25,handletextpad=.55,borderaxespad=.4)
    finish(fig,OUT,"delay")

