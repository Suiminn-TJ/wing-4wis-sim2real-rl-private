"""Direct drawing mode with precise simulation pose. No wall fits, device calibration or extra sensors."""
from anticipation import prepared
from joined_turn import prepare
from station_guard import protection
from v5_plan import compile_task
from v5_watchdog import branch

def compile_drawing(raw):
    original=compile_task(raw)
    ahead,free=prepared(original)
    final,corners=prepare(ahead)
    return final,free,corners

def simulate(sc,config,seed):
    if config!={"layer":"D2"}:raise ValueError("纯路径试验仅使用 D2 精确位姿。")
    with protection() as markers:row,tape=branch(sc,config,seed,"V5-OMNI")
    row["station_alert"]=markers[0] if markers else None
    return row,tape
