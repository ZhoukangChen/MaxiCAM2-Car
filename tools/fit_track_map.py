#!/usr/bin/env python3
"""读取 v0.0 纯循迹跑圈日志，用左右轮编码器里程计拟合赛道 2D 轨迹、总长度与终点前 U 形大弯特征。"""

import argparse
import math
from pathlib import Path
import re
import statistics

TICKS_PER_CM = 87.0
# 轮距初值（cm），用于将 (encR - encL) 换算为航向角（度）；仅影响比例尺，不影响特征点里程。
WHEELBASE_CM = 15.0

RE_KV = re.compile(r"([A-Za-z0-9_]+)=(-?\d+)")
RE_STATE = re.compile(r"state=([A-Z0-9_]+)")


def parse_run(run_dir: Path) -> list[dict]:
    """解析单次跑圈的 nucleo_raw.log，提取 FOLLOW 段的 encL/encR/visCurve/ms。"""
    raw_log = run_dir / "nucleo_raw.log"
    if not raw_log.is_file():
        raise FileNotFoundError(f"找不到日志：{raw_log}")

    samples: list[dict] = []
    started = False
    for line in raw_log.read_text(errors="replace").splitlines():
        if "START_T_CLEARED" in line:
            started = True
            continue
        if "FINISH_T" in line or "state=FINISHED" in line:
            if started:
                break
        if not started or "encL=" not in line:
            continue
        m_st = RE_STATE.search(line)
        kv = {k: int(v) for k, v in RE_KV.findall(line)}
        if "encL" in kv and "encR" in kv:
            samples.append(
                {
                    "state": m_st.group(1) if m_st else "UNKNOWN",
                    "encL": kv["encL"],
                    "encR": kv["encR"],
                    "curve": kv.get("visCurve", 0),
                    "ms": kv.get("ms", 0),
                }
            )
    return samples


def reconstruct_track(samples: list[dict]) -> dict:
    """差分里程计积分重建 2D 轨迹 (x, y, heading_deg) 并定位末尾 U 形大弯。"""
    if len(samples) < 5:
        raise ValueError("有效采样点不足（<5），请确认已烧录 v0.0 并跑完全程。")

    l0, r0, t0 = samples[0]["encL"], samples[0]["encR"], samples[0]["ms"]
    x, y, theta = 0.0, 0.0, 0.0
    prev_l, prev_r = l0, r0
    points = []

    for s in samples:
        dl = (s["encL"] - prev_l) / TICKS_PER_CM
        dr = (s["encR"] - prev_r) / TICKS_PER_CM
        prev_l, prev_r = s["encL"], s["encR"]
        ds = 0.5 * (dl + dr)
        dtheta = (dr - dl) / WHEELBASE_CM
        x += ds * math.cos(theta + 0.5 * dtheta)
        y += ds * math.sin(theta + 0.5 * dtheta)
        theta += dtheta
        dist_cm = 0.5 * ((s["encL"] - l0) + (s["encR"] - r0)) / TICKS_PER_CM
        points.append(
            {
                "dist_cm": dist_cm,
                "ticks": int(0.5 * ((s["encL"] - l0) + (s["encR"] - r0))),
                "ms": s["ms"] - t0,
                "x": x,
                "y": y,
                "heading_deg": math.degrees(theta),
                "visCurve": s["curve"],
            }
        )

    total_cm = points[-1]["dist_cm"]
    total_ticks = points[-1]["ticks"]
    total_s = points[-1]["ms"] / 1000.0

    # 在最后 35% 赛道内查找航向角变化最剧烈的连续大弯（U 形弯，|Δθ| >= 110°）
    tail_start_cm = total_cm * 0.65
    tail_pts = [p for p in points if p["dist_cm"] >= tail_start_cm]
    u_turn_info = None
    if len(tail_pts) >= 5:
        best_span = (0.0, tail_pts[0], tail_pts[-1])
        for i in range(len(tail_pts)):
            for j in range(i + 3, len(tail_pts)):
                if tail_pts[j]["dist_cm"] - tail_pts[i]["dist_cm"] > 140.0:
                    break
                d_ang = abs(tail_pts[j]["heading_deg"] - tail_pts[i]["heading_deg"])
                if d_ang > best_span[0]:
                    best_span = (d_ang, tail_pts[i], tail_pts[j])
        u_turn_info = {
            "delta_deg": best_span[0],
            "start_cm": best_span[1]["dist_cm"],
            "end_cm": best_span[2]["dist_cm"],
            "start_ticks": best_span[1]["ticks"],
            "end_ticks": best_span[2]["ticks"],
        }

    return {
        "total_cm": total_cm,
        "total_ticks": total_ticks,
        "total_s": total_s,
        "u_turn": u_turn_info,
        "points": points,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dirs", nargs="+", type=Path, help="一次或多次跑圈目录（如 vision_run_frames/run_*）")
    args = parser.parse_args()

    results = []
    for d in args.run_dirs:
        samples = parse_run(d)
        res = reconstruct_track(samples)
        results.append((d.name, res))
        u = res["u_turn"]
        print(f"=== {d.name} ===")
        print(f"  采样点数：{len(samples)} | 用时：{res['total_s']:.2f} s")
        print(f"  赛道总长：{res['total_cm']:.1f} cm（{res['total_ticks']} ticks）")
        if u:
            print(
                f"  末尾大弯：Δ航向={u['delta_deg']:.1f}° | "
                f"区间 {u['start_cm']:.1f}..{u['end_cm']:.1f} cm "
                f"（{u['start_ticks']}..{u['end_ticks']} ticks）"
            )

    if len(results) >= 2:
        totals = [r["total_cm"] for _, r in results]
        u_starts = [r["u_turn"]["start_cm"] for _, r in results if r["u_turn"]]
        u_ends = [r["u_turn"]["end_cm"] for _, r in results if r["u_turn"]]
        print("\n================ 多圈拟合汇总 ================")
        print(
            f"  总长均值：{statistics.mean(totals):.1f} cm "
            f"（波动 ±{(max(totals) - min(totals)) / 2:.1f} cm）"
        )
        if u_starts and u_ends:
            print(
                f"  U形弯起点均值：{statistics.mean(u_starts):.1f} cm "
                f"（约 {int(statistics.mean(u_starts) * TICKS_PER_CM)} ticks）"
            )
            print(
                f"  U形弯终点均值：{statistics.mean(u_ends):.1f} cm "
                f"（约 {int(statistics.mean(u_ends) * TICKS_PER_CM)} ticks）"
            )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
