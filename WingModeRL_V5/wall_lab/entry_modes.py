"""Reuse V5's own selector and its original acknowledgments on a plan shared with V5-ENTRY."""
from functools import partial
from unittest.mock import patch
import v5_run
from v5_watchdog import branch
from station_guard import protection

FITS=(41001,41002,41003)
NAMES={"OPT":"V5-OPT","EQUAL":"V5-EQUAL",**{str(k):f"V5-RL-{k}" for k in FITS}}
ENGINE={v:"ENTRY-"+v[3:] for v in NAMES.values()}

def simulate(scene,config,seed,method,keep=None):
    if method not in ENGINE or config!={"layer":"D2"}:
        raise ValueError("在 V5-ENTRY 规划上对比选模时仅接受精确位姿 D2。")
    runner=partial(v5_run.episode,override=keep)
    with protection() as markers,patch.object(v5_run,"episode",runner):
        row,t=branch(scene,config,seed,method)
    row["station_alert"]=markers[0] if markers else None
    return row,t
