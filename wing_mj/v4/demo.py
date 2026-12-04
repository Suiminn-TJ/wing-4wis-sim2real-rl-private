"""Render sealed MuJoCo trajectories and the common-clock presentation HUD."""
import argparse
from contextlib import ExitStack
from functools import lru_cache
import csv
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from .route import FIT_SEEDS, HOLDOUT_SEEDS, heldout_fixture

FPS = 30
SIZE = (1920, 1080)
MODEL_LIMIT = 15_000_000
GIF_LIMIT = 5_000_000
MODE_COLORS = {1: "#579ce4", 2: "#58d4a7", 3: "#f6af61", 5: "#b799ef"}
TEXT = "#edf3fa"
SUBTEXT = "#a8bbcb"
BACKGROUND = "#101a26"
REPLAY_SCENE_FILTER = (
    "[0:v]split[base][panel];[panel]crop=1920:820:0:104,"
    "eq=gamma=1.6:contrast=1.09:saturation=1.18[lit];[base][lit]overlay=0:104"
)


@lru_cache(maxsize=12)
def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    return ImageFont.truetype(name, size)


def parse_rollout(path):
    record = json.loads(path.read_bytes())
    with path.with_suffix(".csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not rows or abs(float(rows[-1]["time_s"])-record["elapsed_s"]) > .025:
        raise ValueError(f"missing final trajectory frame for {path}")
    columns = ("time_s","x_m","y_m","yaw_rad","confirmed_mode","clearance_m","cross_track_m","decoupling_rad")
    readings = np.array([[float(row[c]) for c in columns] for row in rows])
    if not np.isfinite(readings).all() or np.any(np.diff(readings[:,0]) <= 0):
        raise ValueError("invalid native replay timeline")
    return record, readings, rows


def render_model(fixture):
    import mujoco
    from wing_mj.physics import DEFAULT_REF, IMPEDANCE, model_xml

    flat = fixture is not None
    root = ET.fromstring(model_xml(-30,flat,DEFAULT_REF,IMPEDANCE))
    world = root.find("worldbody")
    world.find("body/geom[@name='hull']").set("rgba", ".15 .45 .75 1")
    if fixture is not None:
        world.find("geom[@name='floor']").set("rgba",".21 .27 .34 1")
        for a,b in fixture.deck:
            ET.SubElement(world,"geom",type="capsule",size=".012",rgba=".85 .61 .27 1",
                          fromto=" ".join(map(str,[*a,.014,*b,.014])),contype="0",conaffinity="0")
        for polygon in fixture.obstacles:
            center=polygon.mean(axis=0)
            edge=polygon[1]-polygon[0]
            yaw=math.atan2(edge[1],edge[0])
            half=np.linalg.norm(np.diff(polygon[:3,:],axis=0),axis=1)*.5
            ET.SubElement(world,"geom",type="box",size=f"{half[0]} {half[1]} .2",
                          euler=f"0 0 {yaw}",pos=f"{center[0]} {center[1]} .2",rgba=".55 .24 .16 1")
        for point in fixture.sample(np.linspace(0.,fixture.station[-1],90)):
            ET.SubElement(world,"geom",type="sphere",size=".011",pos=f"{point[0]} {point[1]} .018",
                          rgba=".49 .67 .85 .9",contype="0",conaffinity="0")
    model=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))
    model.vis.global_.offwidth,model.vis.global_.offheight=1920,1080
    model.vis.quality.shadowsize=0
    return mujoco,model


class Replay:
    def __init__(self, path, native=False):
        self.record,self.samples,self.rows=parse_rollout(path)
        self.clock,self.motion=self.samples[:,0],self.samples[:,1:4]
        self.yaw=np.unwrap(self.motion[:,2])
        self.end=float(self.record["elapsed_s"])
        diff=np.diff(self.motion[:,:2],axis=0)
        velocity=(diff[:,0]*np.cos(self.yaw[1:])+diff[:,1]*np.sin(self.yaw[1:]))/np.diff(self.clock)
        signs=np.where((self.samples[1:,4]==1)&(abs(velocity)>=.03),np.sign(velocity),0)
        last=0
        count=0
        changes=[0]
        for sign in signs:
            if sign:
                count+=int(last not in (0,sign))
                last=sign
            changes.append(count)
        self.reversals=np.asarray(changes)
        self.native=None
        if native:
            root=path.parent/"d-native"/path.stem
            archives=sorted(root.glob("attempt-*/native.npz"))
            if not archives:
                raise ValueError("missing native D pose tape")
            with np.load(archives[-1],allow_pickle=False) as data:
                self.native=np.vstack((data["start_pose"],data["poses"].reshape(-1,6)))
            if len(self.native)!= round(self.end*1000)+1:
                raise ValueError("D tape and recorded native duration differ")

    def sample(self,time_s):
        index=max(0,np.searchsorted(self.clock,time_s,side="right")-1)
        if self.native is None:
            pos=[np.interp(time_s,self.clock,self.motion[:,i]) for i in range(2)]
            xyz=(*pos,.053)
            rpy=(0.,0.,np.interp(time_s,self.clock,self.yaw))
        else:
            k=min(len(self.native)-1,round(time_s*1000))
            xyz,rpy=np.split(self.native[k],2)
        return xyz,rpy,self.samples[index],int(self.reversals[index]),self.rows[index]["handover"]


def ffmpeg_binary():
    path=shutil.which("ffmpeg") or str(Path.home()/".local/wing-sim/bin/ffmpeg")
    if not Path(path).is_file():
        raise RuntimeError("ffmpeg is required to encode the native replay")
    return path


def request_pose(mj, model, data, xyz, rpy):
    data.qpos[:3]=xyz
    qx=np.zeros(4)
    qy=np.zeros(4)
    qz=np.zeros(4)
    q=np.zeros(4)
    for v,axis,angle in zip((qx,qy,qz),np.eye(3),rpy,strict=True):
        mj.mju_axisAngle2Quat(v,axis,angle)
    mj.mju_mulQuat(q,qz,qy)
    mj.mju_mulQuat(data.qpos[3:7],q,qx)
    mj.mj_forward(model,data)


def hud(draw, left, width, title, row, reversals, phase, time_local, ended, outcome, duration):
    draw.text((left+36,22),title,fill=TEXT,font=font(30,True))
    status=outcome.upper() if ended else "RUNNING"
    draw.text((left+36,64),f"{status}   {time_local:07.2f} s   /   {phase}",fill=SUBTEXT,font=font(20))
    mode=int(row[4])
    draw.ellipse((left+36,963,left+54,981),fill=MODE_COLORS.get(mode,"#777"))
    draw.text((left+66,956),f"Mode {mode}",fill=TEXT,font=font(23,True))
    gap=row[5]*1000
    values=(f"Decoupling {math.degrees(row[7]):.1f} deg",f"Clearance {gap:.1f} mm",
            f"CTE {abs(row[6])*1000:.1f} mm",f"Reversals {reversals}")
    fields=([.21,.43,.65,.83] if width<=960 else [.21,.40,.57,.73])
    for i,(label,frac) in enumerate(zip(values,fields,strict=True)):
        draw.text((left+int(width*frac),958),label,fill="#f56b63" if i==1 and gap<50 else TEXT,font=font(18))
    draw.text((left+36,1000),"50 mm PHYSICAL CLEARANCE FLOOR",fill="#f18a80",font=font(18))
    if ended:
        draw.text((left+int(width*.61),1000),f"Final {duration:.2f} s",fill=SUBTEXT,font=font(18))


def render_video(target, paths, titles, fixture, *, preview_seconds=None):
    os.environ.setdefault("MUJOCO_GL","egl")
    mj,model=render_model(fixture)
    width,height=SIZE[0]//len(paths),820
    runs=[Replay(p,native=fixture is None) for p in paths]
    duration=max(r.end for r in runs)+1.5
    if preview_seconds is not None:
        duration=min(duration,preview_seconds)
    frames=math.ceil(duration*FPS)
    rate=min(7_000_000,int(13_500_000*8/duration))
    codec=ffmpeg_binary()
    temporary=target.with_name(target.stem+".partial.mp4")
    args=[codec,"-v","error","-y","-f","rawvideo","-pix_fmt","rgb24","-s","1920x1080","-r",str(FPS),
          "-i","-","-filter_complex",REPLAY_SCENE_FILTER,"-an","-c:v","libx264",
          "-preset","fast","-b:v",str(rate),"-maxrate",str(rate),
          "-bufsize",str(rate*2),"-pix_fmt","yuv420p","-movflags","+faststart",str(temporary)]
    try:
        with subprocess.Popen(args,stdin=subprocess.PIPE) as encoder, ExitStack() as stack:
            renderer=stack.enter_context(mj.Renderer(model,height,width))
            data=mj.MjData(model)
            camera=mj.MjvCamera()
            camera.type=mj.mjtCamera.mjCAMERA_FREE
            camera.azimuth,camera.elevation=125.,-56.
            if fixture is not None:
                path=fixture.knots[:,:2]
                camera.lookat[:]=[*path.mean(0),0.]
                camera.distance=max(3.3,1.55*np.linalg.norm(np.ptp(path,axis=0)))
            else:
                camera.distance=3.6
            stopped_panels = {}
            for frame in range(frames):
                t=frame/FPS
                image=Image.new("RGB",SIZE,BACKGROUND)
                for i,run in enumerate(runs):
                    xyz,rpy,sample,reversals,phase=run.sample(min(t,run.end))
                    panel = stopped_panels.get(i)
                    if panel is None:
                        if fixture is None:
                            camera.lookat[:]=xyz
                        request_pose(mj,model,data,xyz,rpy)
                        renderer.update_scene(data,camera=camera)
                        panel = Image.fromarray(renderer.render())
                        if t>=run.end:
                            stopped_panels[i] = panel
                    image.paste(panel,(i*width,104))
                    hud(ImageDraw.Draw(image),i*width,width,titles[i],sample,reversals,phase,min(t,run.end),
                        t>=run.end,run.record["outcome"],run.end)
                pen=ImageDraw.Draw(image)
                pen.text((37,1046),"PHYSICS SIMULATION  /  NATIVE TRAJECTORY REPLAY",fill=SUBTEXT,font=font(17))
                if len(runs)==2:
                    delta=runs[0].end-runs[1].end
                    pen.text((1310,1046),f"{'Finish time' if all(r.record['outcome']=='success' for r in runs) else 'Observed run duration'} difference {delta:+.2f} s",fill=SUBTEXT,font=font(17))
                encoder.stdin.write(image.tobytes())
            encoder.stdin.close()
            if encoder.wait()!=0:
                raise RuntimeError("ffmpeg failed while encoding native frames")
        if temporary.stat().st_size>MODEL_LIMIT:
            raise ValueError("encoded replay over the 15 MB distribution budget")
        probe=shutil.which("ffprobe") or str(Path(codec).with_name("ffprobe"))
        info=json.loads(subprocess.check_output([probe,"-v","error","-select_streams","v:0","-show_entries",
                                                 "stream=width,height,r_frame_rate","-of","json",str(temporary)]))
        if info["streams"]!=[dict(width=1920,height=1080,r_frame_rate="30/1")]:
            raise ValueError("demo must be 1080p at exactly 30 fps")
        temporary.replace(target)
    finally:
        temporary.unlink(missing_ok=True)



def embed_preview(root, gif):
    readme=root/"README.md"
    open_tag="<!-- v4-demo-preview -->"
    close_tag="<!-- /v4-demo-preview -->"
    content=readme.read_text(encoding="utf-8") if readme.exists() else "# WingModeRL\n"
    folder = gif.parent.relative_to(root).as_posix()
    preview=(f"{open_tag}\n![机翼巡检仿真预览]({gif.relative_to(root).as_posix()})\n\n"
             f"[W4 极端工况分屏]({folder}/demo_w4_side_by_side.mp4) · "
             f"[W5 侧方泊车分屏]({folder}/demo_w5_parallel_dock.mp4) · "
             f"[原生 3D 机翼巡检]({folder}/demo_wing_3d_sim2sim.mp4) · "
             f"[V4 基准与验收](docs/v4_final_benchmark.md)\n{close_tag}\n")
    if open_tag in content and close_tag in content:
        start=content.index(open_tag)
        end=content.index(close_tag)+len(close_tag)
        content=content[:start]+preview.rstrip()+content[end:]
    else:
        title,_,tail=content.partition("\n")
        content=title+"\n\n"+preview+"\n"+tail.lstrip("\n")
    readme.write_text(content,encoding="utf-8")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("matrix",type=Path)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    args.output.mkdir(exist_ok=True,parents=True)
    seed,fit=HOLDOUT_SEEDS[0],FIT_SEEDS[0]
    for label, family,condition in (
            ("demo_w4_side_by_side","W4","extreme"),("demo_w5_parallel_dock","W5","nominal")):
        paths=[args.matrix/f"{family}-{seed}-{condition}-{kind}-{f}.json"
               for kind,f in (("Mode-1-Shuffle",0),("V4-RL",fit))]
        render_video(args.output/f"{label}.mp4",paths,("Mode-1-Shuffle","V4-RL (PPO)"),
                     heldout_fixture(family,seed))
    paths=[p for p in sorted(args.matrix.glob("D-*-nominal-V4-RL-*.json"))
           if json.loads(p.read_bytes())["outcome"]=="success"]
    if not paths:
        raise RuntimeError("no sealed successful nominal D policy replay for the demonstration")
    d=args.output/"demo_wing_3d_sim2sim.mp4"
    render_video(d,[paths[0]],("Sloped-wing inspection / MuJoCo",),None)
    gif=args.output/"demo_preview.gif"
    replay = json.loads(paths[0].read_bytes())
    transition = next((e["sim_s"] for e in replay["switch_events"] if e["sim_s"]>=20.),replay["elapsed_s"]/2)
    preview_start = max(0,math.floor(transition)-4)
    subprocess.run([ffmpeg_binary(),"-nostdin","-v","error","-y","-ss",str(preview_start),"-t","6","-i",str(d),"-vf",
                    "fps=10,scale=600:-1:flags=lanczos,split[a][b];[a]palettegen[p];[b][p]paletteuse",
                    "-loop","0",str(gif)],check=True)
    if gif.stat().st_size>GIF_LIMIT:
        raise ValueError("GIF exceeds its 5 MB distribution budget")
    root=Path(__file__).resolve().parents[2]
    if args.output.resolve()==root/"artifacts/v4-demo-videos":
        embed_preview(root,gif.resolve())


if __name__=="__main__":
    main()
