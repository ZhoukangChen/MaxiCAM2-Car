#!/usr/bin/env python3
"""在 Mac 临时目录复现采集与复盘，不打开设备。"""
import contextlib
import csv
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/"tools"))
import monitor_line_follow as monitor
from review_run import review,align
from compare_laps import compare


def check(tmp):
    fw=root/"firmware/line_follow_v1"
    host=tmp/"capture"
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror",str(root/"tests/capture_host.c"),
                    str(fw/"line_control.c"),str(fw/"obstacle.c"),"-o",str(host)],check=True)
    outputs={}
    reviews=[]
    for name in ("clear","hazard","early","no_t","loss","abort","uart","i2c","encoder","timeout"):
        data=subprocess.check_output([str(host),name],text=True)
        print("PASS",name)
        if name not in ("clear","hazard","early","loss"):
            continue
        lines=data.splitlines()
        assert max(len(l) for l in lines)<610
        assert max(sum(len(s)+2 for s in lines[i:i+4]) for i in range(30,len(lines)-5)) < 1152
        run=monitor.RunInfo(tmp,"empty-track",False)
        monitor.iter_serial_lines=lambda *_:iter(lines)
        with contextlib.redirect_stdout(io.StringIO()),contextlib.redirect_stderr(io.StringIO()):
            monitor.collect(SimpleNamespace(port="mock",baud=115200,verbose=False,nominal_base=750,
                                            scenario="empty-track"),run)
            run.finish("closed")
            stats=review(run.path)
        with (run.path/"decisions.csv").open() as f:
            rows=list(csv.DictReader(f))
        assert all(r["fw"]=="3.3" and r["mode"]=="shadow" and None not in r for r in rows)
        assert "bad_ticks" not in run.data
        assert not stats["reference_candidate"]
        if name=="loss":
            assert "run_interrupted" in stats["checks"]
        if name=="early":
            assert "early_finish_check" in stats["checks"]
        if name in ("clear","hazard"):
            assert set(stats["checks"])=={"missing_frame_alignment","camera_incomplete","camera_version_unknown"},stats
            assert stats["route_samples"]>750
            assert bool(stats["stop_intervals"])==(name=="hazard")
            # 只在临时目录生成合成帧表与非空文件占位，测试对齐和归档检查，不验证 JPEG 内容。
            camera=run.path/"camera"
            camera.mkdir()
            with (camera/"vision_frames.csv").open("w",newline="") as stream:
                writer=csv.writer(stream)
                writer.writerow("frame_idx seq flags id dist offset tx_ms fw".split())
                for i,d in enumerate(rows):
                    writer.writerow([i,d["vis_seq"],d["flags"],d["obsId"],d["dist"],d["offset"],int(d["ms"])+70,"3.2"])
                    for kind in ("raw","frame"):
                        (camera/f"{kind}_{i:06d}.jpg").write_bytes(b"stub")
            run.data.update(camera="3.2",sync="copied",camera_stop="stop")
            run.save()
            with contextlib.redirect_stdout(io.StringIO()):
                full=review(run.path)
            assert full["reference_candidate"],full
            reviews.append(sorted(run.path.glob("review_*"))[-1])
            outputs[name]=[(r["ms"],r["state"],r["pwm_l"],r["pwm_r"]) for r in rows]
    assert outputs["clear"]==outputs["hazard"]
    print("PASS identical control output for clear and hazardous video, terminal states and capture continuity")
    with contextlib.redirect_stdout(io.StringIO()):
        compare(reviews,tmp/"comparison.csv")
    with (tmp/"comparison.csv").open(encoding="utf-8-sig") as f:
        bins=list(csv.DictReader(f))
    assert len(bins)==50 and all(d["stop_runs"]=="1" and d["coverage"]=="2" for d in bins)
    try:
        compare([reviews[0]]*2,tmp/"duplicate.csv")
    except ValueError:
        pass
    else:
        raise AssertionError("duplicate accepted")
    print("PASS two synthetic runs, 50 bins, duplicate excluded")
    frames=[dict(seq=i%256,flags=129,id=0,dist=255,offset=0,tx_ms=i*33,frame_idx=i) for i in range(600)]
    controls=[dict(vis_seq=i%256,flags=129,obsId=0,dist=255,offset=0,ms=i*33+203,vis_age=3) for i in range(600)]
    assert align(controls,frames)=={i:i for i in range(600)}
    assert not align(controls[:40],frames)
    print("PASS sequence rollover and ambiguous alignment rejected")


if __name__=="__main__":
    with tempfile.TemporaryDirectory() as tmp:
        check(Path(tmp))
