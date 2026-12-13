#!/usr/bin/env python3
"""只读复盘一轮实测。里程沿轮迹估计，绝不把绕行路程直接当赛道进度。"""
import argparse
import csv
import json
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

VERSION = "3.3"
ACTIVE = {"START_SEEK_T", "START_CLEAR_T", "FOLLOW"}
STOP = {"brake", "urgent"}


def rows(path):
    if path.is_file():
        with path.open(encoding="utf-8-sig", newline="") as f:
            yield from csv.DictReader(f)


def number(row, name):
    return int(row.get(name) or 0)


def signature(row, camera):
    if camera:
        return tuple(number(row, k) for k in ("seq", "flags", "id", "dist", "offset"))
    return tuple(number(row, k) for k in ("vis_seq", "flags", "obsId", "dist", "offset"))


def align(controls, frames):
    """用相同载荷的收发时差投票。出现多个同样可信的回绕周期时放弃对齐。"""
    index = defaultdict(list)
    for f in frames:
        index[signature(f, True)].append(f)
    votes, seen = Counter(), set()
    for d in controls:
        key = signature(d, False)
        rx = number(d, "ms") - number(d, "vis_age")
        if (rx, key) in seen or number(d, "vis_age") > 180:
            continue
        seen.add((rx, key))
        for f in index[key]:
            delta = rx - number(f, "tx_ms")
            votes[round(delta / 25)] += 1
    if not votes:
        return {}
    peaks = {k:sum(votes[j] for j in range(k-2, k+3)) for k in votes}
    k = max(peaks, key=peaks.get)
    other = max((v for j,v in peaks.items() if abs(j-k) > 8), default=0)
    if peaks[k] < 4 or other >= peaks[k] * 0.90:
        return {}
    matches = {}
    for i,d in enumerate(controls):
        tx = number(d, "ms") - number(d, "vis_age") - k*25
        if number(d, "vis_age") > 180:
            continue
        candidates = [f for f in index[signature(d, False)] if abs(number(f, "tx_ms")-tx) <= 80]
        if len(candidates) == 1:
            matches[i] = candidates[0]["frame_idx"]
    return matches


def write_csv(path, names, data):
    with path.open("x", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, names)
        writer.writeheader()
        writer.writerows(data)


def review(run, ticks_per_cm=87.0):
    meta_file = run / "versions.json"
    meta = json.loads(meta_file.read_text()) if meta_file.is_file() else {}
    controls = list(rows(run / "decisions.csv"))
    frames = list(rows(run / "camera/vision_frames.csv"))
    if not controls and not frames:
        raise ValueError("缺少决策记录和相机帧表")
    matches = align(controls, frames)
    hazards, route, issues = [], [], []
    last_key = None
    ended = False
    states = []
    for i,d in enumerate(controls):
        state, reason = d["state"], d["decision"]
        ms = number(d, "ms")
        if state not in ACTIVE and state != "FINISHED" and route and not ended:
            issues.append("run_interrupted")
            ended = True
        if state in ACTIVE and ended:
            issues.append("new_run_or_reset")
        if state in ACTIVE and d.get("mode") != "shadow":
            issues.append("not_shadow")
        in_run = (state in ACTIVE or (state == "FINISHED" and route)) and not ended
        if in_run and d.get("mode") == "shadow":
            seq = number(d, "sample")
            if not states or states[-1] != state:
                states.append(state)
            if d.get("fw") != "3.3" or d.get("monitor") != VERSION:
                issues.append("version_mismatch")
            l,r = number(d,"totalL"),number(d,"totalR")
            if not route:
                if seq != 1 or l or r:
                    issues.append("missing_start")
            else:
                prev = route[-1]
                if seq != prev["sample"] + 1 or not 0 < ms-prev["ms"] <= 50:
                    issues.append("sample_gap")
                if l-prev["totalL"] != number(d,"dl") or r-prev["totalR"] != number(d,"dr"):
                    issues.append("encoder_discontinuity")
            if number(d,"vis_age") > 180 or reason == "stale":
                issues.append("vision_stale")
            route.append(dict(sample=seq, ms=ms, state=state, totalL=l, totalR=r,
                              s_cm=round((l+r)/(2*ticks_per_cm), 2),
                              right_minus_left=r-l, raw=d["raw"], pos=d["pos"], conf=d["conf"],
                              curve=d["vis_curve"], line_conf=d["vis_conf"], decision=reason,
                              frame_idx=matches.get(i, "")))
            ended = state == "FINISHED"
        # 对同一连续目标合并，避免把每个 25 ms 的预判都算作一次误报。
        key = (d["obsId"], reason, state)
        if reason in STOP | {"approach", "verify", "stale"}:
            if key != last_key or ms-hazards[-1]["end_ms"] not in range(0, 151):
                hazards.append(dict(start_ms=ms, end_ms=ms, state=state, decision=reason,
                                    obsId=d["obsId"], dist=d["dist"], limit=d["limit"],
                                    speed=d["speed"], vis_seq=d["vis_seq"],
                                    frame_idx=matches.get(i,""), samples=1))
            else:
                hazards[-1]["end_ms"] = ms
                hazards[-1]["samples"] += 1
            last_key = key
        else:
            last_key = None
    if states != ["START_SEEK_T","START_CLEAR_T","FOLLOW","FINISHED"]:
        issues.append("incomplete_state_sequence")
    if meta.get("scenario") != "empty-track" or meta.get("nucleo") != "3.3" or meta.get("mode") != "shadow":
        issues.append("not_verified_empty_capture")
    if meta.get("status") != "closed" or meta.get("bad_ticks"):
        issues.append("incomplete_recording")
    if not route or min(route[-1]["totalL"],route[-1]["totalR"]) <= 0:
        issues.append("no_forward_distance")
    if route and route[-1]["ms"] - route[0]["ms"] < 18000:
        issues.append("early_finish_check")
    if meta.get("monitor") != VERSION:
        issues.append("monitor_version_unknown")
    if not meta_file.is_file() or meta.get("run_id") != run.name:
        issues.append("run_id_unverified")
    snapshots = list(rows(run / "nucleo_telemetry.csv"))
    if not snapshots or any(number(row,"txDrop") for row in snapshots):
        issues.append("telemetry_missing_or_dropped")
    if route and any(not row["frame_idx"] for row in route):
        issues.append("missing_frame_alignment")
    if meta.get("camera") != "3.2" or meta.get("sync") != "copied" or meta.get("camera_stop") != "stop":
        issues.append("camera_incomplete")
    if not frames or any(x.get("fw") != "3.2" for x in frames):
        issues.append("camera_version_unknown")
    if len({frame["frame_idx"] for frame in frames}) != len(frames):
        issues.append("duplicate_frame")
    for frame in frames:
        idx = frame["frame_idx"].zfill(6)
        images = [run/"camera"/f"{prefix}_{idx}.jpg" for prefix in ("raw","frame")]
        if any(not path.is_file() or not path.stat().st_size for path in images):
            issues.append("image_missing")
            break
    stamp = datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d_%H%M%S_%f")
    dest = run / ("review_" + stamp)
    dest.mkdir()
    summary = dict(reviewer=VERSION, run=run.name, scenario=meta.get("scenario","unknown"),
                   nucleo=meta.get("nucleo","unknown"), camera=meta.get("camera","unknown"),
                   monitor=meta.get("monitor","unknown"), states=states,
                   controls=len(controls), camera_rows=len(frames), matched=len(matches),
                   route_samples=len(route), ticks_per_cm=ticks_per_cm,
                   estimated_cm=route[-1]["s_cm"] if route else None,
                   decision_counts=dict(Counter(d["decision"] for d in controls)),
                   stop_intervals=sum(h["decision"] in STOP for h in hazards),
                   reference_candidate=not issues, checks=sorted(set(issues)))
    (dest/"summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2)+"\n")
    write_csv(dest/"events.csv","start_ms end_ms state decision obsId dist limit speed vis_seq frame_idx samples".split(),hazards)
    if route:
        write_csv(dest/"route.csv",list(route[0]),route)
    print("复盘目录", dest)
    print("待人工核对的完整参考圈" if not issues else "仅供诊断", *summary["checks"])
    return summary


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run",type=Path)
    ap.add_argument("--ticks-per-cm",type=float,default=87.0)
    args=ap.parse_args()
    if not 0 < args.ticks_per_cm < 1e6:
        ap.error("换算比例必须是合理正数")
    try:
        review(args.run,args.ticks_per_cm)
    except (OSError,ValueError,KeyError,TypeError,AttributeError) as exc:
        ap.error(f"记录不完整，保留原始数据。{exc}")
