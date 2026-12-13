#!/usr/bin/env python3
"""只比较人工确认完整的空场参考圈。输出用于复盘，不能用于定时重放。"""
import argparse
import csv
import json
from pathlib import Path
from statistics import median


def compare(reviews, output):
    if len(reviews) < 2:
        raise ValueError("至少需要两次独立的有效采集")
    runs, lengths, bins = set(), [], [[] for _ in range(50)]
    for folder in reviews:
        summary=json.loads((folder/"summary.json").read_text())
        if not summary["reference_candidate"] or summary["reviewer"] != "3.3":
            raise ValueError(f"{folder} 未通过参考圈完整性检查")
        run=summary["run"]
        if run in runs:
            raise ValueError("同一轮的不同复盘不能重复计入")
        runs.add(run)
        with (folder/"route.csv").open() as f:
            rows=list(csv.DictReader(f))
        if not rows or rows[-1]["state"] != "FINISHED":
            raise ValueError("缺少终点")
        length=float(rows[-1]["s_cm"])
        lengths.append(length)
        if length <= 0:
            raise ValueError("无有效里程")
        # 保留相对行程和左右轮差，不假定有效轮距，不外推绝对坐标。
        samples=[[] for _ in bins]
        prev=None
        for row in rows:
            s=float(row["s_cm"])
            if s < 0 or (prev is not None and s < prev-1.0):
                raise ValueError(f"{run} 检测到回退，请检查编码器和赛道记录")
            prev=s
            samples[min(49,int(50*s/length))].append(row)
        for batch,out in zip(samples,bins):
            if len(batch)<2:
                continue
            first,last=batch[0],batch[-1]
            dist=float(last["s_cm"])-float(first["s_cm"])
            if dist<=0:
                continue
            differential=(int(last["right_minus_left"])-int(first["right_minus_left"]))/dist
            curves=[int(e["curve"]) for e in batch if int(e["line_conf"])>=60]
            out.append((differential,median(curves) if curves else None,
                        any(e["decision"] in {"urgent","brake"} for e in batch)))
    if max(lengths)/min(lengths)>1.10:
        raise ValueError("参考圈里程相差超过 10%，先查提前停车或车轮打滑")
    with output.open("x",encoding="utf-8-sig",newline="") as f:
        writer=csv.writer(f,lineterminator="\n")
        writer.writerow(["from_pct","to_pct","runs","coverage","median_start_cm",
                         "median_diff_ticks_per_cm","min_diff","max_diff","median_curve","stop_runs"])
        for i,group in enumerate(bins):
            diff=[e[0] for e in group]
            curve=[e[1] for e in group if e[1] is not None]
            writer.writerow([2*i,2*(i+1),len(runs),len(group),round(median(lengths)*i/50,2),
                             round(median(diff),2) if diff else "",round(min(diff),2) if diff else "",
                             round(max(diff),2) if diff else "",median(curve) if curve else "",
                             sum(e[2] for e in group)])
    print("已比较",sorted(runs),"里程 cm",lengths)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("reviews",nargs="+",type=Path,help="每轮的 review_… 子目录")
    ap.add_argument("--out",type=Path,required=True,help="新的 CSV 文件路径")
    args=ap.parse_args()
    try:
        compare(args.reviews,args.out)
    except (OSError,ValueError,KeyError) as exc:
        ap.error(str(exc))
