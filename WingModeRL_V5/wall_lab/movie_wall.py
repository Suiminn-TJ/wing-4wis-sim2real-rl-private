"""Render actual archived MuJoCo qpos. No extrapolation past termination."""
import argparse,math
from unittest.mock import patch
import numpy as np
from PIL import ImageDraw
import v5_video as video
import v5_view
from common import write,sha
from replay_wall import VIRTUAL,unpack,log_for
from one_wall import LABELS
from travel_study import W,verify

CASES={
 "fork":("P10_1213209__D2__1219704","ENTRY-RL-41001","KEEP-41001-82","原地转向 · 是否需要切到 SPIN","branch",4.),
 "saving":("P10_1213203__D2__1219703","ENTRY-RL-41003","KEEP-41003-44","同一次决策 · 切到 CRAB 后节省 0.72 秒","branch",2.),
 "axle":("P10_1213209__fresh_tour__1219701","X17A","X17W","多段巡检 · 同一条线上的轮角回转与停车","speed",4.),
 "inspection":("P10_1213206__fresh_tour__1219701","X17P","X17A","连续巡检 · 将 156.5° 转动安排在已有拐点","speed",3.),
 "tour":("P10_1213001__fresh_tour__1219701",None,"X17A","四处朝向标注 · 终点逆时针掉头，再沿原路返回","speed",3.),
 "entry":("P10_1148306__fresh_join__1149701","X17M","X17A","进入拐点 50 mm 时的车头误差 · 限值 3°","speed",1.5),
 "coverage":("P10_1148304__fresh_join__1149701","X17A","X34A","可见墙面不足 · 仅扩大仿真回波范围","speed",2.),
 "fresh":("P10_1148300__fresh_join__1149701","X17P","X17M","短间隔双朝向 · 相同测距和初态","speed",2.),
 "joined":("P10_1129319__fresh_corner__1129701","X17C","X17M","连续同向转动 · 在原拐点一次完成","speed",2.),
 "bend":("P10_1114229__fresh_phase__1116104","X17P","X17C","同一条折线 · 利用原拐点完成转向","speed",2.),
 "neighbor":("P10_1103400__fresh_common__1105104","X17","X17P","同一帧回波 · 1.7 米内的邻束取样","speed",2.),
 "shared":("DeviceRight__same_m3__1105201","Z17","X17","同一台雷达 · 向东移动，3 至 7 米设备朝南","task",2.),
 "rotary":("DeviceRight__rolling_mount__1053901","V17","Z17","测距安装角有偏差 · 独立标定前后","task",2.),
 "veto":("P9__rolling_mount__1053901","V17","I17","测距角度有误 · 发现方向不一致后请求退出","speed",3.),
 "device":("DeviceRight__look_right__1046801",None,"V17","向东直走 10 m · 第 3 至 7 m 设备朝南","task",2.),
 "stall":("P10_1024120__sweep_unknown__1026503","R","K17","短段停滞 · 重新安排自由段朝向","speed",2.),
 "range":("P10_1024102__sweep_unknown__1026501","R","R34","有效测距范围 · 固定地图与路线","scan",2.),
 "moving":("P9__rolling__1026301","U","R","复合巡检 · 转动中的测距畸变","scan",3.),
 "sweep":("P1__rolling__1026301","U","R","移动中逐束测距 · 按第一束计龄","scan",2.),
 "ahead":("P10_978119__critical__994101","J","K","提前调整自由段的车头","speed",3.),
 "surface":("P10_998000__check_yaw__1000801","H","J","在墙角检查连续回波","pos",2.),
 "mount":("P3__unknown_mount__994101","J","JC","测距安装角漏标 3°","task",2.),
 "map":("P1__rotated_map__986101","Y","H","位置与航向同时偏转 −3°","pos",2.),
 "jump":("P1__jump__986101","S","H","第 9 秒航向偏差从 −3° 跳至 +3°","yaw",2.),
 "start":("P5__typical__994105","S","H","起步即要求固定朝向 · 原线折返","task",2.),
 "bridge":("P9__typical__994101","W","H","复合巡检 · 短时缺少已知墙面","pos",3.),
 "blocked":("P10_957409__blocked__991401","S","H","起点受限 · 保持原保护","gap",2.),
}
NAMES={"X17H":"自动停转","X17L":"自由区规划","X17J":"联合转身","Z17J":"联合转身","X34J":"联合转身 3.4 m",
       "X20A":"定向 2.0 m","X24A":"定向 2.4 m","X20W":"转身 2.0 m","X24W":"转身 2.4 m","X34W":"转身 3.4 m","X17F":"进点定向 · 平滑修正","Z17F":"独立设备 · 平滑修正","X17G":"整点转向 · 平滑修正","X17B":"行驶分担 · 平滑修正","AXLE":"舵轮回转","A":"进点前定向","O":"联合转向","X17W":"舵轮回转对照","OPT":"规则选模","EQUAL":"等速选模",**{str(k):"PPO "+str(k) for k in (41001,41002,41003)},"X17A":"定向 1.7 m","X34A":"定向 3.4 m","X17M":"合转 1.7 m","X34M":"合转 3.4 m","Z17M":"独立测距 1.7 m","Z34M":"独立测距 3.4 m","X17C":"拐点转向","Z17C":"独立标定 · 拐点转向","X17P":"邻束取样","Z17P":"独立标定 · 邻束取样","X17":"同机共用标定","X34":"共用标定 3.4 m","Z34":"独立标定 3.4 m","I17":"方向核对 4 s","D17":"按位移核对","Z17":"独立标定","V17":"全向 1.7 m","V34":"提前规划 3.4 m","L34":"平顺性对照","K17":"提前规划 1.7 m","K34":"提前规划 3.4 m","R34":"测距 3.4 m","R24":"测距 2.4 m","R":"逐束运动校正","U":"逐束未校正","G":"同时采集参考","K":"提前姿态规划","JC":"独立安装标定","J":"表面连续性","H":"墙面融合","Y":"只校正航向","W":"仅用已知墙面","N":"原版全向","S":"轮速时间对齐","F":"轮速初版"}
REASONS={"timeout":"超时","device_axis":"设备超差","direction_conflict":"方向不一致","no_progress":"进展停滞","time_reserve":"时间保护","blocked_start":"起点受阻","wall_lost":"观测失效","protection":"保护中止","dock_miss":"终点超差",
         "wall_disagree":"墙面冲突","pose_conflict":"定位冲突"}
class Panel(video.Panel):
    metric="pos"
    primary="H"
    def __init__(self,path,dual):
        super().__init__(path,dual)
        # Keep planned turns unwrapped even at exactly +/- pi and 2*pi.
        self.target=self.rows[:,4].copy()
        self.heading=np.unwrap(self.rows[:,3])
        self.heading+=2*math.pi*round((self.sc["legs"][0]["theta0"]-self.heading[0])/(2*math.pi))
        self.angles=np.degrees([self.target,self.heading])
        self.variant=LABELS[self.run["method"]]
        self.name="V5 · "+("测距 1.7 m" if self.primary in ("R24","R34") and self.variant=="R" else NAMES[self.variant])
        if self.primary=="X17C" and self.variant=="X17P":self.name="V5 · 边走边转"
        if self.primary=="X17A":self.name="V5 · "+("分段转向" if self.variant=="X17M" else "提前定向")
        if self.sc["id"]=="P10_1213206":self.name="V5 · "+("边走边转" if self.variant=="X17P" else "拐点转向")
        if self.sc["id"]=="P10_1213001":self.name="V5 · 进点全向"
        if self.primary=="X34A":self.name="V5 · "+("测距 1.7 m" if self.variant=="X17A" else "测距 3.4 m")
        if self.primary=="X17M" and self.variant=="X17P":self.name="V5 · 边走边转"
        if self.primary=="X17M" and self.variant=="X17M" and self.sc["id"]=="P10_1148300":self.name="V5 · 拐点转向"
        if self.primary=="X17M" and self.variant=="X17C":self.name="V5 · 分段转动"
        if self.primary=="X17P" and self.variant=="X17":self.name="V5 · 固定抽样"
        raw,used,delta=log_for(self.a)
        d=self.metric
        self.error={"scan":delta[:,3],"pos":delta[:,3],"yaw":delta[:,1],"task":(self.angles[1]-self.angles[0]+180)%360-180,
                    "speed":self.rows[:,6]*1000,"gap":1000*self.f["clearance"]}[d]
        self.label={"scan":"位置估计误差 / mm","pos":"位置估计误差 / mm","yaw":"航向估计误差 / °","task":"实际车头误差 / °","speed":"行驶速度 / mm/s","gap":"真实净空 / mm"}[d]
        self.hue=video.ACCENT if self.variant==self.primary or (self.variant,self.primary)==("X17J","J") else video.BLUE
    def chart(self,im,x,y,w,h,i,dual):
        if not dual:return super().chart(im,x,y,w,h,i,dual)
        d=ImageDraw.Draw(im)
        lo,hi={"scan":(0,50),"pos":(0,300),"yaw":(-7,7),"task":(-4,4),"speed":(0,400),"gap":(0,100)}[self.metric]
        assert np.min(self.error)>=lo and np.max(self.error)<=hi,(self.path,min(self.error),max(self.error))
        video.label(d,(x,y),self.label,21,video.INK,"b")
        video.label(d,(x+w,y),f"{self.error[i]:.2f}",22,self.hue,"m","rm")
        x0,y0=x+43,y+29
        x1,y1=x+w-5,y+h-49
        tx=x0+(x1-x0)*self.t/self.end
        sy=lambda a:y1-(y1-y0)*(a-lo)/(hi-lo)
        for event in self.m["angles"]:
            if "start_s" in event:
                left,right=[x0+(x1-x0)*event[k]/self.end for k in ("start_s","end_s")]
                d.rectangle((left,y0,right,y1),fill="#FFF0D4" if event["ok"] else "#FEE2D9")
        scale={"scan":(0,25,50),"pos":(0,150,300),"speed":(0,200,400),"gap":(0,50,100),"yaw":(-6,0,6),"task":(-3,0,3)}[self.metric]
        for a in scale:
            video.label(d,(x0-8,sy(a)),str(a),16,video.SLATE,"n","rm")
            d.line((x0,sy(a),x1,sy(a)),"#BB7953" if self.metric=="task" and a else video.LIGHT,2)
        if i>0:d.line(list(zip(tx[:i+1],sy(self.error[:i+1]))),self.hue,3,joint="curve")
        changes=np.r_[0,np.where(np.diff(self.rows[:,7]))[0]+1,len(self.t)]
        for a,b in zip(changes,changes[1:]):
            d.rectangle((tx[a],y1+4,tx[min(b,len(self.t)-1)],y1+11),video.MC[int(self.rows[a,7])])
        d.line((tx[i],y0,tx[i],y1+12),video.INK,2)
        video.dot(d,(tx[i],sy(self.error[i])),5,self.hue)
        v=self.a["trace"][i]
        if i>=len(self.t)-1:
            note="末帧已交权" if self.m["released"] else "末帧未交权"
        elif v[26]:note="停车交权中"
        elif "wall_log" in self.a:
            z=self.a["wall_log"]
            k=min(i+1,len(z)-1)
            packet=int(max(0,z[k,13]))
            if self.primary in ("X17C","X17M","Z17M","X34M","Z34M","X17A","X34A") and self.sc["legs"][int(self.f["public_leg"][i])].get("corner_pivot"):note="拐点停转"
            elif self.primary=="X17P" and "phase_checks" in self.a and any(0<=k-a[0]<25 and a[-1] for a in self.a["phase_checks"]):note="邻束参与更新"
            elif z[k,30]:note="观测失效"
            elif z[k,13]<0:note="正在等首帧"
            elif z[k,33]>=0 and packet>z[k,33]:note="相邻帧核对"
            else:note="墙面可观测" if z[k,29] else "观测失效"
        else:note="轮速与定位"
        video.label(d,(x,y+h-12),note,19,video.SLATE if self.m["released"] or i<len(self.t)-1 else video.RED,"b")
        if self.primary=="X17A" and self.sc["id"]=="P10_1148306":
            turn,=[s for s in self.m["segments"] if s.get("rotation")]
            result="进点偏差 %.2f°"%turn["start_error_deg"] if self.t[i]>=turn["start_s"]-.02 else "进点限值 3°"
        elif self.metric=="speed":result="全程近停 %.2f s"%self.m["no_motion_s"]
        elif self.metric in ("task","yaw"):
            result="区间峰值 %.2f°"%self.m["max_constraint_deg"]
        elif self.metric=="gap":
            result="限停 %.2f s"%self.m["guard_block_s"]
        else:result="最大偏移 %.1f mm"%max(self.error)
        video.label(d,(x+w,y+h-12),result,19,video.SLATE,"r","rm")

class DevicePanel(Panel):
    """Illustrate the measured body yaw and rigid axis of this specific right-looking task."""
    def __init__(self,path,dual):
        super().__init__(path,dual)
        assert not dual and self.sc["id"]=="DeviceRight"
        self.name="V5 · 全向执行"
        self.offset=self.sc["input"]["device_yaw_deg"]
        self.device=self.angles[1]+self.offset
        self.color="#754FC4"
        self.arc=self.m["angles"][0]
        # Only the annotation at right expresses the actual device axis. No sensor mesh is added.
    def draw(self,im,t,offset):
        super().draw(im,t,offset)
        i=max(0,min(len(self.t)-1,np.searchsorted(self.t,t,side="right")-1))
        d=ImageDraw.Draw(im)
        x=offset+1148
        xx,yy=self.map.at(self.rows[i,1:3])
        p=(x+xx*.5,204+yy*.5)
        a=math.radians(self.device[i])
        step=57.
        tip=(p[0]+step*math.cos(a),p[1]-step*math.sin(a))
        video.arrow(d,p,tip,self.color,5,13)
        video.dot(d,p,4,self.color)
        for st in (3,7):
            xx,yy=self.map.at((st,0))
            u=x+xx*.5
            d.line((u,314,u,424),"#DAAD64",2)
            video.label(d,(u,445),str(st)+" m",19,video.SLATE,"m","mm")
        video.label(d,(x+20,233),"设备相对车头左偏 25°",21,self.color,"b")
        video.label(d,(x+667,233),"东 →     南 ↓",20,video.SLATE,"r","rm")
        video.label(d,(x+668,507),f"当前里程   {self.rows[i,1]:.2f} m",19,video.SLATE,"r","rm")
        video.label(d,(x+320,166),f"设备轴 {self.device[i]:+.1f}°",20,self.color,"b")
        video.label(d,(offset+706,166),f"车头 {self.angles[1,i]:+.1f}°",21,video.INK,"b","rm")
    def chart(self,im,x,y,w,h,i,dual):
        d=ImageDraw.Draw(im)
        video.label(d,(x,y),"世界坐标系朝向 / °",23,video.INK,"b")
        for pos,c,s in ((300,video.ACCENT,"车头"),(414,self.color,"设备轴"),(548,video.ORANGE,"指定朝向")):
            d.line((x+pos,y,x+pos+23,y),c,5)
            video.label(d,(x+pos+30,y),s,19,video.SLATE)
        x0,x1=x+54,x+w-5
        y0,y1=y+37,y+h-63
        sx=lambda a:x0+(x1-x0)*a/self.end
        sy=lambda a:y0+(y1-y0)*(40-a)/180
        start,end=self.arc["start_s"],self.arc["end_s"]
        d.rectangle((sx(start),y0,sx(end),y1),fill="#FFF0D4")
        for mark in (25,0,-45,-90,-115):
            d.line((x0,sy(mark),x1,sy(mark)),video.LIGHT,2)
            video.label(d,(x0-8,sy(mark)),str(mark),17,video.SLATE,"m","rm")
        d.line((sx(start),sy(-90),sx(end),sy(-90)),video.ORANGE,9)
        video.label(d,((sx(start)+sx(end))*.5,y0+20),"设备朝南  −90°",19,video.ORANGE,"b","mm")
        for v,c in ((self.angles[1],video.ACCENT),(self.device,self.color)):
            if i:d.line(list(zip(sx(self.t[:i+1]),sy(v[:i+1]))),c,4,joint="curve")
            video.dot(d,(sx(self.t[i]),sy(v[i])),5,c)
        d.line((sx(self.t[i]),y0,sx(self.t[i]),y1),video.INK,2)
        for sec in (0,10,20,30,40):
            video.label(d,(sx(sec),y1+19),str(sec)+" s",16,video.SLATE,"m","mm")
        indices=np.r_[0,np.where(np.diff(self.rows[:,7]))[0]+1,len(self.t)]
        for a,b in zip(indices,indices[1:]):
            d.rectangle((sx(self.t[a]),y1+37,sx(self.t[min(b,len(self.t)-1)]),y1+44),video.MC[int(self.rows[a,7])])
        video.label(d,(x0,y1+73),"区间内设备最大误差",20,video.SLATE,"r")
        video.label(d,(x1,y1+73),f'{self.arc["peak_deg"]:.3f}°   /   3.000°',21,self.color,"m","rm")

class InterventionPanel(video.Panel):
    """The two branches share an exact prefix. Display historical confirmation, not inferred mode."""
    def __init__(self,path,dual):
        super().__init__(path,dual)
        self.event=self.run["event"]
        self.control=self.run["changed"]
        self.name="V5 · "+("保留 OMNI" if self.control else "PPO "+str(self.event["fit"]))
        speed=self.a["qpos_qvel"]
        idle=(np.linalg.norm(speed[:,15:17],axis=1)<.018)&(abs(speed[:,20])<.035)
        self.paused=np.cumsum(idle*(self.f["exiting"]==0)*(self.f["dwell"]==0)*self.f["dt"])
        assert abs(self.paused[-1]-self.m["no_motion_s"])<1.e-7
        self.changes=np.r_[0,np.nonzero(np.diff(self.rows[:,7]))[0]+1,len(self.t)]
        self.confirmed=np.array([r["sim_s"] for r in self.run["events"]])
        assert len(self.confirmed)==self.m["switches"]
    def chart(self,im,x,y,w,h,i,dual):
        d=ImageDraw.Draw(im)
        ev=self.event
        time=self.t[i]
        onset=ev["t"]
        name=video.MODES[ev["requested"]]
        text=("沿用 OMNI 至本段结束" if self.control else "PPO 请求 "+name)
        active=time>=onset and time<=ev["keep_last_s"]+.02
        color=video.ACCENT if self.control else video.BLUE
        video.label(d,(x,y),f"{onset:.2f} s   /   "+text,21,color if active else video.INK,"b")
        video.label(d,(x,y+38),"分支前状态一致" if time<onset else ("原地转向时，角差为剩余转角" if name=="SPIN" else "同一段上执行各自指令") if active else "后续决策沿用原策略",18,video.SLATE)
        now=min(i,len(self.t)-1)
        left,right=x+2,x+w-8
        xa=lambda t:left+(right-left)*min(t/self.end,1.)
        y0=y+78
        d.rectangle((left,y0,right,y0+22),video.LIGHT)
        for a,b in zip(self.changes[:-1],self.changes[1:]):
            if a>now:break
            start=xa(self.t[a]);end=xa(self.t[min(now,b)])
            d.rectangle((start,y0,end,y0+22),video.MC[int(self.rows[a,7])])
        d.line((xa(onset),y0-12,xa(onset),y0+26),video.ORANGE,4)
        d.line((xa(time),y0-4,xa(time),y0+26),video.INK,3)
        video.label(d,(left,y0+44),"0",16,video.SLATE)
        video.label(d,(right,y0+44),f"{self.end:.2f} s",16,video.SLATE,"m","rm")
        video.label(d,(left,y+158),f"累计近停 {self.paused[i]:.2f} s",19,video.INK,"b")
        video.label(d,(right,y+158),f"确认换模 {np.count_nonzero(self.confirmed<=time+1.e-8)} 次",19,color,"b","rm")
        if i==len(self.t)-1:
            video.label(d,(left,y+194),"已停稳交权" if self.m["released"] else "交权未确认",17,video.SLATE)
            rms=self.m.get("dense_rms_m")
            label=f"横向 RMSE  {1000*rms:.2f} mm" if rms is not None else "未走完 · 无全程误差"
            video.label(d,(right,y+194),label,17,video.SLATE,"r","rm")
        else:video.label(d,(left,y+194),"橙线标记干预时刻，首换计入统计",17,video.SLATE)

class SteeringPanel(Panel):
    """Four measured steering axes on a common clock, with cumulative near-still times."""
    def __init__(self,path,dual):
        super().__init__(path,dual)
        self.name="V5 · "+{"X17W":"舵轮回转","X17J":"联合转身","X17A":"进点前定向"}[self.variant]
        self.live=np.cumsum((self.f["exiting"]==0)*self.f["dt"])
        self.phi=np.degrees(self.a["wheels"][:,0])
        assert self.phi.shape==(len(self.t),4) and np.max(abs(self.phi))<110.
        state=self.a["qpos_qvel"]
        still=(np.linalg.norm(state[:,15:17],axis=1)<.018)&(self.f["exiting"]==0)&(self.f["dwell"]==0)
        self.stationary=np.cumsum(still*self.f["dt"])
        paused=still&(np.abs(state[:,20])<.035)
        self.paused=np.cumsum(paused*self.f["dt"])
        assert abs(self.paused[-1]-self.m["no_motion_s"])<1.e-7
        assert self.end<=135
    def chart(self,im,x,y,w,h,i,dual):
        d=ImageDraw.Draw(im)
        video.label(d,(x,y),"仿真轮角 / °",20,video.INK,"b")
        palette=("#1569AF","#DB7621","#168764","#8146B5")
        left,right=x+44,x+w-3
        up,down=y+26,y+h-61
        tx=left+(right-left)*self.t/135.
        sy=lambda a:down-(down-up)*(a+110.)/220.
        for value in (-100,0,100):
            video.label(d,(left-5,sy(value)),str(value),15,video.SLATE,"n","rm")
            d.line((left,sy(value),right,sy(value)),video.LIGHT,2)
        for k,(color,text) in enumerate(zip(palette,("FL","FR","RL","RR"))):
            u=x+140+k*73
            d.line((u,y,u+20,y),color,4)
            video.label(d,(u+27,y),text,17,color,"b")
            # A 100 ms display interval at 4x. Include the current logged 20 ms sample.
            indices=np.unique(np.r_[np.arange(0,i,5),i])
            if i:d.line(list(zip(tx[indices],sy(self.phi[indices,k]))),color,2,joint="curve")
            video.dot(d,(tx[i],sy(self.phi[i,k])),3,color)
        markers=np.r_[0,np.flatnonzero(np.diff(self.rows[:,7]))+1,len(self.t)]
        for u,v in zip(markers,markers[1:]):
            d.rectangle((tx[u],down+1,tx[min(v,len(self.t)-1)],down+6),video.MC[int(self.rows[u,7])])
        d.line((tx[i],up,tx[i],down+7),video.INK,2)
        for sec in (0,30,60,90,120):
            video.label(d,(left+(right-left)*sec/135.,down+19),str(sec)+" s",14,video.SLATE,"m","mm")
        video.label(d,(x,y+h-11),f'累计近停 {self.paused[i]:.2f} s',18,video.SLATE,"b")
        text=f'执行 {self.live[i]:.2f} / 125 s' if self.primary=="J" else f'含原地转动 {self.stationary[i]:.2f} s'
        video.label(d,(x+w,y+h-11),text,18,self.hue,"b","rm")

class SharedPanel(Panel):
    """The instrument axis is scored only in the marked zone, including its boundaries."""
    def __init__(self,path,dual):
        super().__init__(path,dual)
        self.name="V5 · "+("只校准定位" if self.variant=="Z17" else "共用标定")
        self.axis=(self.angles[1]+self.m["physical_device_deg"]+180.)%360.-180.
        self.arc=self.m["angles"][0]
        self.enter=self.arc["start_s"]
        self.leave=self.arc["end_s"]
        self.delta=(self.axis+90.+180.)%360.-180.
    def chart(self,im,x,y,w,h,i,dual):
        d=ImageDraw.Draw(im)
        video.label(d,(x,y),"实际设备轴",20,video.INK,"b")
        target="−90°" if self.enter<=self.t[i]<=self.leave else "自由"
        video.label(d,(x+w,y),f"{self.axis[i]:+.2f}°   /   {target}",21,self.hue,"b","rm")
        x0,y0=x+42,y+30
        x1,y1=x+w-5,y+h-54
        sx=lambda t:x0+(x1-x0)*t/self.end
        sy=lambda a:y1-(y1-y0)*(a+4.)/8.
        shade="#E3F3ED" if self.arc["ok"] else "#FBE9E2"
        d.rectangle((sx(self.enter),y0,sx(self.leave),y1),fill=shade)
        for a in (-3,0,3):
            video.label(d,(x0-7,sy(a)),str(a)+"°",16,video.SLATE,"n","rm")
            d.line((x0,sy(a),x1,sy(a)),"#BE7747" if a else video.LIGHT,2)
        mask=(self.t>=self.enter)&(self.t<=min(self.leave,self.t[i]))
        if mask.sum()>1:d.line(list(zip(sx(self.t[mask]),sy(self.delta[mask]))),self.hue,4)
        d.line((sx(self.t[i]),y0,sx(self.t[i]),y1),video.INK,2)
        if mask[i]:video.dot(d,(sx(self.t[i]),sy(self.delta[i])),5,self.hue)
        for sec in (0,10,20,30,40):video.label(d,(sx(sec),y1+13),str(sec)+"s",14,video.SLATE,"m","mm")
        video.label(d,(x,y+h-11),"强制区内设备误差峰值",18,video.SLATE)
        video.label(d,(x+w,y+h-11),f'{self.arc["peak_deg"]:.3f}°',21,self.hue,"m","rm")
    def draw(self,im,t,offset):
        super().draw(im,t,offset)
        i=max(0,min(len(self.t)-1,np.searchsorted(self.t,t,side="right")-1))
        d=ImageDraw.Draw(im)
        u,v=self.map.at(self.rows[i,1:3])
        origin=(offset+16+u*.5,746+v*.5)
        a=math.radians(self.axis[i])
        end=(origin[0]+38*math.cos(a),origin[1]-38*math.sin(a))
        video.arrow(d,origin,end,"#7951C2",4,11)
        video.label(d,(offset+35,770),"紫色设备轴 · 安装 +22°",18,"#6C44A9","b")
        d.rectangle((offset+18,926,offset+422,969),fill="#F0F5F7")
        video.label(d,(offset+35,946),f'车头目标换算采用 {self.m["planning_device_deg"]:+.3f}°',18,video.INK,"b")

def render(case,preview=None):
    tag,a,b,title,metric,speed=CASES[case]
    paths=[VIRTUAL/(tag+"__"+m) for m in (a,b) if m]
    target=W/"scratch"/(case+"_frame.png") if preview is not None else W/"movies"/(case+".mp4")
    with patch.object(v5_view,"unpack",unpack),patch.object(video,"unpack",unpack),patch.object(video,"Panel",InterventionPanel if metric=="branch" else SteeringPanel if case=="axle" else SharedPanel if case=="shared" else DevicePanel if case=="device" else Panel),\
         patch.object(Panel,"metric",metric),patch.object(Panel,"primary",b),patch.dict(video.REASONS,REASONS):
        info=video.render(paths,target,speed=speed,title=title,preview=preview)
    if info:
        write(target.with_suffix(".json"),dict(info,traces=[p.name for p in paths],metric=metric))
    return target

def personal_movie(folder):
    with patch.object(video,"Panel",Panel),patch.dict(video.REASONS,REASONS):
        info=video.render([folder/"run"],folder/"replay.mp4")
    write(folder/"replay.json",info)

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("case",nargs="+",choices=CASES)
    p.add_argument("--preview",type=float)
    a=p.parse_args()
    print(verify())
    for k in a.case:print(render(k,a.preview))
