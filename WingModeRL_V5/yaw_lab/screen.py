"""Render verified MuJoCo frames, one sealed pair or a local run. No new simulation."""
from pathlib import Path
from unittest.mock import patch
import math

import numpy as np
from PIL import ImageDraw
import v5_video as video
import v5_view
from common import write
from registry import LAB

PAIRS={
 "p1":("P1__yaw_deg_3__810001","base","F","中段朝右 · 恒定航向偏差 3°"),
 "lag":("P1__late_fix__986101","F","S","中段朝右 · 偏差 −3° 与定位延迟 80 ms"),
}
LABELS={"base":"原版全向","F":"校正 + 平滑","S":"时间戳对齐","Fwarm":"独立预标定",
        "Cdir":"平移变换校正","Ccmd":"指令方向估计","smooth":"单独平滑","A":"法向积分","B":"速度扰动观测","C":"轮速校正"}

class Panel(video.Panel):
    def __init__(self,path,dual):
        super().__init__(path,dual)
        self.adapter=self.run["observer"]["variant"]
        self.name="V5 · "+LABELS[self.adapter]
        self.deg=(self.angles[1]-self.angles[0]+180)%360-180
        self.offset=self.a["yaw_log"][1:,3]

    def chart(self,im,x,y,w,h,i,dual):
        if not dual:return super().chart(im,x,y,w,h,i,dual)
        draw=ImageDraw.Draw(im)
        video.label(draw,(x,y),"真实角差 / °",22,video.INK,"b")
        video.label(draw,(x+w,y),"无航向补偿" if self.adapter=="base" else "估计偏差 %+.2f°"%self.offset[i],19,video.SLATE,"r","rm")
        x0,y0=x+41,y+29
        x1,y1=x+w-4,y+h-48
        sx=lambda v:x0+(x1-x0)*v/self.end
        sy=lambda v:y1-(y1-y0)*(v+6)/12
        for event in self.m["angles"]:
            if "start_s" in event:
                draw.rectangle((sx(event["start_s"]),y0,sx(event["end_s"]),y1),fill="#FFF0D4" if event["ok"] else "#FEE2D9")
        for a in (-3,0,3):
            video.label(draw,(x0-9,sy(a)),str(a),17,video.SLATE,"n","rm")
            draw.line((x0,sy(a),x1,sy(a)),video.LIGHT if a==0 else "#d39265",2)
        t=sx(self.t)
        # The ±6° axis is fixed across both panels; all demo errors fit in it.
        assert np.max(abs(self.deg))<6
        if i>0:draw.line(list(zip(t[:i+1],sy(self.deg[:i+1]))),video.BLUE,3,joint="curve")
        changes=np.r_[0,np.where(np.diff(self.rows[:,7]))[0]+1,len(self.t)]
        for a,b in zip(changes,changes[1:]):
            draw.rectangle((t[a],y1+3,t[min(b,len(self.t)-1)],y1+10),video.MC[int(self.rows[a,7])])
        draw.line((t[i],y0,t[i],y1+11),video.INK,2)
        video.dot(draw,(t[i],sy(self.deg[i])),5,video.BLUE)
        peak=self.m["max_constraint_deg"]
        video.label(draw,(x+2,y+h-12),"区间峰值  %.3f°"%peak,21,video.ACCENT if self.m["ok"] else video.RED,"b")
        video.label(draw,(x+w,y+h-12),"容差 ±3°",19,video.SLATE,"r","rm")

def duo(case,preview=None):
    from desk import unpack
    tag,a,b,title=PAIRS[case]
    paths=[LAB/"registered"/(tag+"__"+m) for m in (a,b)]
    file=LAB/"scratch"/(case+"_frame.png") if preview is not None else LAB/"movies"/(case+".mp4")
    with patch.object(v5_view,"unpack",unpack),patch.object(video,"unpack",unpack),patch.object(video,"Panel",Panel):
        info=video.render(paths,file,speed=2.,title=title,preview=preview)
    if info:write(file.with_suffix(".json"),info)
    return file

def personal_movie(path):
    with patch.object(video,"Panel",Panel):
        video.render([path/"run"],path/"replay.mp4")
