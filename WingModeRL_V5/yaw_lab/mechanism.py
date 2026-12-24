"""Truth-side diagnostics only. Never used while controlling the vehicle."""
from types import SimpleNamespace
from statistics import mean
from functools import lru_cache
import numpy as np
from audit import SurveyDistance,route_view,fixture
from common import load,write,table
from metrics import fields
from registry import LAB,REG,validate,scene
from study import read_data
from wing_mj.v3.route import wrap

@lru_cache(maxsize=16)
def envelope(key):
    return SurveyDistance(SimpleNamespace(route=route_view(fixture(scene(key)))))

def measure():
    E=LAB/"evidence"
    code=validate()
    side=[]
    gaps=[]
    for j in load(REG/"schedule.json"):
        k=j["scene"]
        steady=k=="P1" and j["stage"]=="replication"
        tight=k=="T7A" and j["stage"]=="replication"
        common=j["profile"]=="rotated_map" and j["method"]=="F"
        if not (steady or tight or common):continue
        m,t=read_data(j,code)
        f=fields(t)
        data={k:j[k] for k in ("tag","scene","seed","method","profile")}
        lag=t["yaw_log"][1:]
        err=wrap(lag[:,1]-f["yaw"])
        if steady:
            # Center two metres of the 3..7 m arrow. Report both signed projection and RMS.
            ok=(f["x"]>=4.)&(f["x"]<=6.)
            vx,vy=t["qpos_qvel"][:,15],t["qpos_qvel"][:,16]
            sign=1 if np.median(err[ok])>=0 else -1
            side.append(dict(**data,n=int(ok.sum()),sign=sign,speed_mps=float(np.mean(vx[ok])),
                y_signed_mm=float(np.mean(f["y"][ok])*1e3),y_rms_mm=float(np.sqrt(np.mean(f["y"][ok]**2))*1e3),
                y_opposite_bias_mm=float(-sign*np.mean(f["y"][ok])*1e3),
                vy_signed_mmps=float(np.mean(vy[ok])*1e3),raw_offset_deg=float(np.median(np.degrees(err[ok]))),
                raw_free_slip_prediction_mmps=float(-np.mean(vx[ok])*np.sin(sign*np.pi/60)*1000),
                p_only_prediction_mm=float(-np.mean(vx[ok])*np.tan(sign*np.pi/60)/3.6*1000)))
        if tight or common:
            gap=envelope(k)
            # Evaluate all three poses at the END of the same tick. Only the first column
            # uses the conservative minimum over the 1 ms subsamples in that tick.
            i=int(np.argmin(f["clearance"]))
            x,y,a=f["x"][i],f["y"][i],f["yaw"][i]
            u,v,b=f["pub_x"][i],f["pub_y"][i],f["pub_yaw"][i]
            true=1000*gap([x,y,a])
            shifted=1000*gap([u,v,a])
            public=1000*gap([u,v,b])
            gaps.append(dict(**data,failure=m["stats"]["failure"],t_s=f["time"][i],
                truth_window_mm=f["clearance"][i]*1000,truth_at_sample_mm=true,
                public_xy_true_heading_mm=shifted,public_at_sample_mm=public,
                from_xy_mm=shifted-true,from_yaw_at_public_xy_mm=public-shifted,
                xy_pose_error_mm=float(1000*np.hypot(u-x,v-y)),yaw_error_deg=float(np.degrees(wrap(b-a))),
                released=m["stats"]["released"],guard_block_s=m["stats"]["guard_block_s"],
                final_speed_mps=m["stats"]["final_speed_mps"]))
    assert len(side)==40 and len(gaps)==60
    table(E/"steadystate.csv",side)
    table(E/"gap_decomposition.csv",gaps)
    a=[x for x in side if x["method"]=="base"]
    b=[x for x in gaps if x["method"]=="base"]
    x=dict(P1_mid_speed_mps=mean(z["speed_mps"] for z in a),P1_signed_against_bias_mm=mean(z["y_opposite_bias_mm"] for z in a),
        P1_velocity_mmps=mean(abs(z["vy_signed_mmps"]) for z in a),P1_simple_model_mm=mean(abs(z["p_only_prediction_mm"]) for z in a),
        T7A_min_overstatement_mm=min(z["public_at_sample_mm"]-z["truth_at_sample_mm"] for z in b),
        T7A_mean_xy_component_mm=mean(z["from_xy_mm"] for z in b),
        T7A_mean_yaw_component_mm=mean(z["from_yaw_at_public_xy_mm"] for z in b))
    write(E/"mechanism.json",x)
    print(x)

if __name__=="__main__":measure()
