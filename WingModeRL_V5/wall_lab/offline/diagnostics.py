"""Diagnostic tables and figures. Counts refer to distinct scans, raw messages, or clock ticks as noted."""
from collections import Counter
import csv
import json
import math
import numpy as np


def vector(rows, key):
    return np.asarray([r.get(key) if r.get(key) is not None else np.nan for r in rows], float)


def distribution(rows, key):
    a = vector(rows, key)
    a = a[np.isfinite(a)]
    result = dict(n=int(len(a)), missing=len(rows)-len(a))
    if len(a):
        quantiles = np.percentile(a, [0, 5, 50, 95, 99, 100])
        result.update(dict(zip(("min", "p05", "p50", "p95", "p99", "max"), map(float, quantiles))))
        result.update(mean=float(np.mean(a)), std=float(np.std(a)))
    return result


def bands(rows):
    valid = [r for r in rows if "chords" in r]
    return dict(scans=len(rows), measured=len(valid), unmeasured=len(rows)-len(valid),
                counts={k: sum(int(r[k]) for r in valid) for k in ("below_16", "below_3", "scarce")},
                rates={k: sum(int(r[k]) for r in valid)/len(valid) if valid else None
                       for k in ("below_16", "below_3", "scarce")},
                distribution={k: distribution(valid, k) for k in
                              ("base_chords", "base_sectors", "chords", "sectors", "coverage_pct", "on_map_chords")})


def timing(rows):
    return dict(messages=len(rows), status=dict(Counter(r["status"] for r in rows)),
                invalid=sum(not r["valid"] for r in rows),
                delay_over_200ms=sum(r["delay_ms"] > 200 for r in rows),
                **{k: distribution(rows, k) for k in
                   ("delay_ms", "recv_interval_ms", "sample_interval_ms", "delta_delay_ms")})


def summary(calibration, ledger, ticks, channels):
    visible = [r for r in ledger if r["submitted"]]
    base = []
    for row in ledger:
        if "base_chords" not in row:
            continue
        n, s = row["base_chords"], row["base_sectors"]
        base.append(dict(chords=n, sectors=s, base_chords=n, base_sectors=s, coverage_pct=s*100/12,
                         below_16=int(n<16), below_3=int(s<3), scarce=int(n<16 or s<3)))
    corrected = [r for r in ticks if r["ready"] and r["new_pose"] and r["dx_mm"] is not None]
    third = [r for r in calibration if r["window"] == "third"]
    full = calibration[-1]
    first = next((r for r in ticks if r["fault"]), None)
    return dict(
        survey=dict(full=full, segment_reasons=dict(Counter(r["reason"] for r in third)),
                    segment_angles_deg=distribution(third, "calibrated_mount_deg"),
                    accepted_prefixes=sum(r["qualified"] for r in calibration if r["window"] == "prefix"),
                    prefixes=sum(r["window"] == "prefix" for r in calibration)),
        wall=dict(all_scans=bands(ledger), submitted=bands(visible), base_geometry=bands(base),
                  late_only_after_gridding=sum(r.get("delay_ms", 0) <= 200 < r.get("decision_age_ms", 0) for r in ledger),
                  status=dict(Counter(r["status"] for r in ledger)),
                  decision_signals=dict(Counter(r["signal"] for r in visible)),
                  support_source=dict(Counter(r.get("support_source", "unavailable") for r in ledger)),
                  used=sum(r["used"] for r in ledger),
                  neighbor_used=sum(bool(r["used"] and r["neighbor_taken"]) for r in ledger),
                  direct_updates=sum(bool(r["used"] and r["signal"] == "valid") for r in ledger),
                  overlap_updates=sum(bool(r["used"] and r["signal"] == "overlap") for r in ledger)),
        timestamps=dict(scan_delay_ms=distribution(ledger, "delay_ms"),
                        scan_decision_age_ms=distribution(ledger, "decision_age_ms"),
                        **{k: timing(rows) for k, rows in channels.items()}),
        estimation=dict(ticks=len(ticks), ready_ticks=sum(r["ready"] for r in ticks),
                        first_fault=first["fault"] if first else None, first_fault_ns=first["tick_ns"] if first else None,
                        updates_with_aligned_pose=len(corrected),
                        correction={k: distribution(corrected, k) for k in ("dx_mm", "dy_mm", "norm_mm", "dyaw_deg")},
                        ticks_distribution={k: distribution(ticks, k) for k in
                            ("dlio_age_ms", "wheel_age_ms", "wheel_spread_ms", "imu_age_ms",
                             "wheel_residual_mps", "wall_age_ms")}),
        interpretation="Causal recording-time diagnostics only. Corrections are not truth errors. "
                       "Receive delay includes recording. Geometry-only rows have no authority to resume tracking.")


def clean(v):
    if isinstance(v, dict):
        return {k: clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [clean(x) for x in v]
    if isinstance(v, np.generic):
        v = v.item()
    return None if isinstance(v, float) and not math.isfinite(v) else v


def dump(file, data):
    file.write_text(json.dumps(clean(data), ensure_ascii=False, allow_nan=False, indent=2)+"\n", encoding="utf-8")


def csv_file(path, rows):
    keys = list(dict.fromkeys(k for row in rows for k in row))
    with path.open("x", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=keys)
        writer.writeheader()
        for row in rows:
            writer.writerow(clean(row))


def series(rows, name, start):
    return np.asarray([(int(r[name])-start)/1e9 for r in rows])


def receiver_timing(rows, pose, offset_ns):
    """Optional consumer timestamps. Match exact DLIO headers, never nearest reception."""
    from sources import ns
    stamps = Counter(r["stamp_ns"] for r in pose)
    delays = {r["stamp_ns"]: r["delay_ms"] for r in pose}
    counts = Counter(ns(r["stamp_ns"])+offset_ns for r in rows)
    result = []
    prev = None
    for raw in rows:
        stamp = ns(ns(raw["stamp_ns"])+offset_ns)
        callback = ns(raw["callback_ns"])
        pub = ns(raw["publish_ns"]) if raw.get("publish_ns") else None
        state = "matched"
        if stamps[stamp] == 0:
            state = "unmatched"
        elif stamps[stamp] != 1 or counts[stamp] != 1:
            state = "ambiguous"
        elif callback < stamp or (pub is not None and not stamp <= pub <= callback):
            state = "clock_conflict"
        elif prev and callback < prev["callback_ns"]:
            state = "receive_order"
        row = dict(stamp_ns=stamp, callback_ns=callback, publish_ns=pub, status=state,
                   bag_delay_ms=delays.get(stamp), callback_delay_ms=None, delta_delay_ms=None,
                   processing_ms=None, delivery_ms=None)
        if state == "matched":
            row["callback_delay_ms"] = (callback-stamp)/1e6
            if prev:
                row["delta_delay_ms"] = row["callback_delay_ms"]-prev["callback_delay_ms"]
            if pub is not None:
                row.update(processing_ms=(pub-stamp)/1e6, delivery_ms=(callback-pub)/1e6)
            prev = row
        result.append(row)
    return result


def callback_summary(rows, n_pose):
    matched = [r for r in rows if r["status"] == "matched"]
    return dict(available=bool(rows), status=dict(Counter(r["status"] for r in rows)), dlio_messages=n_pose,
                matched=len(matched), over_200ms=sum(r["callback_delay_ms"] > 200 for r in matched),
                **{k: distribution(matched, k) for k in ("callback_delay_ms", "delta_delay_ms",
                                                         "processing_ms", "delivery_ms")})


def figures(out, cal, scans, ticks, pose, callbacks=()):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MaxNLocator

    blue, green, red, grey = "#25598b", "#087666", "#c04428", "#65778b"
    plt.rcParams.update({"font.size": 10, "axes.titleweight": "bold", "axes.spines.top": False,
                         "axes.spines.right": False, "axes.grid": True, "grid.alpha": .18,
                         "axes.axisbelow": True, "lines.linewidth": 1.15, "figure.facecolor": "white"})

    def finish(fig, name):
        fig.savefig(out/name, dpi=220, bbox_inches="tight")
        plt.close(fig)

    def limit(ax, y, label):
        ax.axhline(y, color=red, linestyle="--", label=label, linewidth=1.2)

    def empty(ax, msg):
        ax.text(.5, .6, msg, ha="center", va="center", transform=ax.transAxes, color=grey)

    start = int(ticks[0]["tick_ns"])
    ts = series(scans, "recv_ns", start)
    fig, axes = plt.subplots(2, 2, figsize=(12.5, 6.6), layout="constrained",
                             gridspec_kw={"width_ratios": [2, 1]})
    fig.suptitle("Wall evidence per scan   /   one sector = 30 degrees", fontsize=15)
    for (ax, hist), metric, gate, label in zip(axes, ("chords", "sectors"), (16, 3),
                                               ("Direction inliers", "Occupied sectors out of 12")):
        y = vector(scans, metric)
        seen = np.isfinite(y)
        tested = vector(scans, "submitted").astype(bool) & seen
        ax.scatter(ts[seen & ~tested], y[seen & ~tested], color=grey, s=5, alpha=.48, label="Geometry only")
        ax.scatter(ts[tested], y[tested], color=green, s=6, label="Submitted to estimator")
        limit(ax, gate, "Gate")
        ax.set(xlabel="Receipt time (s)", ylabel=label, ylim=(0, max(gate*1.4, y[seen].max()*1.14) if seen.any() else gate*1.4))
        ax.legend(loc="upper right", ncol=3, fontsize=8)
        if seen.any():
            bins = np.arange(-.5, 13, 1) if metric == "sectors" else min(40, int(max(y[seen]))+1)
            hist.hist(y[seen], bins=bins, color=blue, alpha=.82)
            hist.axvline(gate, color=red, linestyle="--")
            hist.set_title(f"Below {gate}    {int((y[seen] < gate).sum())} / {int(seen.sum())}")
        else:
            empty(hist, "No comparable geometry")
        hist.set(xlabel=label, ylabel="Scans")
        hist.xaxis.set_major_locator(MaxNLocator(integer=True))
    finish(fig, "01_walls.png")

    fig, axes = plt.subplots(3, 1, figsize=(11.8, 7.6), layout="constrained")
    fig.suptitle("Independent mounting survey   /   full interval only for acceptance", fontsize=15)
    tests = [r for r in cal if r["window"] in ("full", "prefix") and r.get("scans")]
    if tests:
        times = series(tests, "end_ns", tests[0]["start_ns"])
        angle = vector(tests, "fit_deg") + vector(tests, "prior_deg")
        accepted = vector(tests, "qualified").astype(bool)
        axes[0].plot(times, angle, color=blue, marker=".")
        axes[0].scatter(times[accepted], angle[accepted], color=green, marker="o", label="Accepted")
        axes[0].scatter(times[~accepted], angle[~accepted], color=red, marker="x", label="Rejected")
        axes[0].axhline(tests[0]["prior_deg"], linestyle=":", color=grey, label="Prior")
        axes[0].set_ylabel("Mount yaw (deg)")
        axes[0].legend(ncol=3)
        axes[1].plot(times, vector(tests, "rms_mm")/8, "o-", color=blue, label="RMS / 8 mm")
        axes[1].plot(times, vector(tests, "split_deg")/.5, "s-", color=green, label="Split / 0.5 deg")
        limit(axes[1], 1, "Limit")
        axes[1].legend(ncol=3)
        axes[1].set(xlabel="Acquired survey duration (s)", ylabel="Error / limit")
        for ax in axes[:2]:
            if not np.isfinite(angle).any():
                empty(ax, "No fit before rejection")
    else:
        for ax in axes[:2]:
            empty(ax, "No calibration points")
    labels = [("Full" if r["window"]=="full" else "Third" if r["window"]=="third"
               else "Prefix" if r["window"]=="prefix" else "Source") + "\n" + r["reason"] for r in cal]
    axes[2].bar(range(len(cal)), np.ones(len(cal)), color=[green if r["qualified"] else red for r in cal])
    axes[2].set(yticks=[], title="Green = accepted    /    red = rejected or unavailable")
    axes[2].set_xticks(range(len(cal)), labels, rotation=32, ha="right", fontsize=8)
    finish(fig, "02_mount.png")

    fig, axes = plt.subplots(4, 1, figsize=(12.8, 9.7), layout="constrained", sharex=True)
    fig.suptitle("Pose timing and aligned corrections   /   no trajectory ground truth", fontsize=15)
    t = series(ticks, "tick_ns", start)
    raw = series(pose, "recv_ns", start)
    axes[0].plot(raw, vector(pose, "delay_ms"), color=blue, label="DLIO receipt minus acquisition")
    axes[0].plot(t, vector(ticks, "dlio_age_ms"), color=green, alpha=.8, label="Age at decision")
    axes[0].plot(ts, vector(scans, "delay_ms"), ".", color=grey, markersize=2, label="Scan arrival age")
    link = [r for r in callbacks if r["status"] == "matched"]
    if link:
        receipt = series(link, "callback_ns", start)
        axes[0].plot(receipt, vector(link, "callback_delay_ms"), color="#834c9d", label="Consumer callback")
        axes[1].plot(receipt, vector(link, "delta_delay_ms"), color="#834c9d", label="Consumer callback")
    limit(axes[0], 200, "200 ms")
    axes[0].legend(ncol=4, fontsize=8)
    axes[1].plot(raw, vector(pose, "delta_delay_ms"), color=blue, label="Recorder")
    if link:
        axes[1].legend(ncol=2)
    axes[1].axhline(0, color=grey, lw=.7)
    ready = [r for r in ticks if r["ready"] and r["new_pose"] and r["dx_mm"] is not None]
    if ready:
        x = series(ready, "tick_ns", start)
        for k, c in (("dx_mm", blue), ("dy_mm", green), ("norm_mm", grey)):
            axes[2].plot(x, vector(ready, k), color=c, label=k)
        axes[2].legend(ncol=3)
        axes[3].plot(x, vector(ready, "dyaw_deg"), color=blue)
    else:
        for ax in axes[2:]:
            empty(ax, "No usable aligned corrections")
    stop = next((r for r in ticks if r["fault"]), None)
    for ax, label in zip(axes, ("Latency (ms)", "Delay change (ms)", "Position (mm)", "Yaw (deg)")):
        ax.set_ylabel(label)
        if stop:
            ax.axvline((int(stop["tick_ns"])-start)/1e9, ls=":", color=red, lw=1.5)
    if stop:
        axes[-1].text(.98, .87, "Latched: "+stop["fault"], color=red, transform=axes[-1].transAxes, ha="right")
    axes[-1].set_xlabel("Time from first common receipt (s)")
    finish(fig, "03_timing.png")
