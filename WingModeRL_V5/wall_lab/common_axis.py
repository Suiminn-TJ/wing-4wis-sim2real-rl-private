"""A single rigid scanner for localization and the user's arrow. Never assume this for a second device."""
from copy import deepcopy
import math
from plan_wall import EXTRINSIC
from v5_exam import series,inspect
from quality import axis_check

FIXED={"same_m3":-3.,"same_p3":3.,"same_zero":0.}
FRESH="fresh_common"
PROFILES=(*FIXED,FRESH)
METHODS=("V17","Z17","X17")


def task(raw,method,fit_deg=None):
    """The planner only receives the nominal mount or an estimate from an earlier capture."""
    if method not in METHODS:raise ValueError("同机标定仅支持 V17、Z17 或 X17。")
    marks=raw.get("heading_constraints",[])
    if not any(isinstance(z,dict) and z.get("axis")=="device" for z in marks):
        raise ValueError("同机试验需要至少一个设备方向区间。仅指定车头时，请选普通工况。")
    if raw.get("device_yaw_deg")!=EXTRINSIC["yaw"]:
        raise ValueError("同机试验使用标称 +25° 的测距安装座。请确认设备与测距雷达相同，其他设备请选分离工况。")
    if method=="X17" and (fit_deg is None or not math.isfinite(fit_deg)):
        raise ValueError("缺少已验证的测距安装角标定结果。")
    used=deepcopy(raw)
    if method=="X17":used["device_yaw_deg"]=float(fit_deg)
    return used


def physical_scene(sc,actual):
    """Scoring/rendering only. Keep compiled path, timing and original ordered gates unchanged."""
    assumed=sc["input"]["device_yaw_deg"]
    correction=math.radians(assumed-actual)
    targets=[dict(a,yaw0=a["yaw0"]+correction,yaw1=a["yaw1"]+correction)
             if a["axis"]=="device" else a for a in sc["arrows"]]
    return dict(sc,arrows=targets,input=dict(sc["input"],device_yaw_deg=actual))


def score(sc,tape,z,sensor,tag):
    """Only after termination. The original result remains necessary. Physical axes can veto only."""
    actual=sensor["mount_deg"]+sensor["drift_deg"]
    real=physical_scene(sc,actual)
    axes=axis_check(sc,tape,tag,actual=actual)
    physical=inspect(real,*series(tape))
    by_id={a["index"]:a for a in physical["angles"]}
    assert len(axes)==len(by_id)
    for a in axes:
        b=by_id[a["index"]]
        assert a["axis_ok"]==b["ok"],(a,b)
        if a["samples"]:assert abs(a["max_error_deg"]-b["peak_deg"])<1e-6
    devices=[a for a in axes if a["axis"]=="device"]
    assert devices
    passed=bool(z["ok"]) and physical["intervals_ok"]
    reason=("device_axis" if z["ok"] and not passed else z["failure"])
    result=dict(z,ok=int(passed),failure=reason,strict_capped_s=z["elapsed_s"] if passed else 135.,
        before_axis_ok=int(z["ok"]),before_axis_failure=z["failure"],before_axis_peak_deg=z["max_constraint_deg"],
        physical_device_deg=actual,planning_device_deg=sc["input"]["device_yaw_deg"],
        physical_device_met=sum(x["axis_ok"] for x in devices),device_zones=len(devices),
        device_peak_deg=max((x["max_error_deg"] for x in devices if x["samples"]),default=None))
    for k in ("angles","intervals_ok","max_constraint_deg","arrows_passed","entry_error_deg"):
        if k in physical:result[k]=physical[k]
    assert not result["ok"] or z["ok"]
    return result,axes
