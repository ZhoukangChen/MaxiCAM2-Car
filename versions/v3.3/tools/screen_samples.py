#!/usr/bin/env python3
"""用现有照片清单重复离线筛查，仅在人工窗口内测特征，不代替相机实测。"""
import argparse
import ast
import csv
import hashlib
from pathlib import Path
import numpy as np
from PIL import Image
from scipy.ndimage import find_objects, label

ROOT = Path(__file__).resolve().parents[3]
INVENTORY = ROOT / "调试记录/2026-12-13-视觉样本清单.csv"
SCRIPT = ROOT / "versions/v3.2/firmware/vision_uart_v2/maix_vision_uart4_v2.py"
# 320×240 人工观察窗，含少量背景。用于检查主体被颜色条件切碎的情况，不作精确真值框。
MIXED = {
    154: [(99,20,153,81),(233,27,272,81)],
    156: [(45,51,64,91),(173,65,194,90)],
    159: [(204,83,240,116),(253,76,301,128)],
    160: [(16,32,61,87)],
    162: [(136,37,166,79)],  # 前后两个模型重叠，作为一个区域
    164: [(251,30,295,78)]
}


# 远处可能有金色物，仅取地面区域。俯拍只作额外反例，不用于实车尺度判断。
GROUND = {151:(60,23,241,140),152:(25,60,310,128),
          156:(15,105,288,190),157:(0,117,302,182)}


def lab(pixels):
    rgb = np.asarray(pixels,dtype=float)/255
    lin = np.where(rgb<.04045,rgb/12.92,((rgb+.055)/1.055)**2.4)
    matrix = np.array([[.4124564,.3575761,.1804375],[.2126729,.7151522,.0721750],[.0193339,.119192,.9503041]])
    t = lin @ matrix.T / [.95047,1,1.08883]
    x,y,z = np.moveaxis(np.where(t>(6/29)**3,np.cbrt(t),t*841/108+4/29),2,0)
    return np.stack((116*y-16,500*(x-y),200*(y-z)),axis=2)


def metrics(image, bounds, colors):
    x,y,u,v = bounds
    h,w = image.shape[:2]
    sample = image[((np.arange(y,v)+.5)*h/240).astype(int)[:,None],
                   ((np.arange(x,u)+.5)*w/320).astype(int)]
    C = lab(sample)
    selected = np.zeros(C.shape[:2],dtype=bool)
    for a,b,c,d,e,f in colors:
        selected |= np.all((C>=[a,c,e])&(C<=[b,d,f]),axis=2)
    mat,n = label(selected,np.ones((3,3)))
    if not n:
        return dict(pixel_count=0,fill_pct=0,baseline=0)
    counts = np.bincount(mat.ravel())[1:]
    ix = counts.argmax()
    by,bx = find_objects(mat)[ix]
    W,H = bx.stop-bx.start,by.stop-by.start
    fill = int(counts[ix]*100//(W*H))
    # 只近似尺寸和实心条件，不推断车宽、距离、实时确认或转向。
    bottom = y+by.stop-1
    solid = fill>=62 and H>=15 and (100*H>=38*W or (y+by.start<=1 and H>=26))
    size = W >= (8 if x+bx.start<=1 or x+bx.stop>=319 else 12) and counts[ix] >= (
        70 if bottom<45 else 160 if bottom<90 else 260)
    mask = mat==ix+1
    rgb = sample[mask].astype(float)
    lum = C[:,:,0][mask]
    # 金色模型通常比印刷黄更偏橙。中位数降低局部高光和红字的影响。
    warm = (rgb[:,0]-rgb[:,1])/np.maximum(1,rgb[:,0]+rgb[:,1])
    # 固定同一连通域，假设 R/G 比例有 ±5% 变化，评估颜色指标单独使用的风险。
    def shifted(scale):
        red = rgb[:,0]*scale
        return round(float(np.median((red-rgb[:,1])/np.maximum(1,red+rgb[:,1])))*100,2)
    return dict(pixel_count=int(counts[ix]),fill_pct=fill,baseline=int(solid and size),
                width=W,height=H,box=",".join(map(str,[x+bx.start,y+by.start,W,H])),
                warm_pct=round(float(np.median(warm))*100,2),
                warm_lo=shifted(.95),warm_hi=shifted(1.05),
                light_spread=round(float(np.percentile(lum,90)-np.percentile(lum,10)),1),
                yellow_pct=round(float(np.mean(C[:,:,2][mask]>=26))*100,1))


def screen():
    colors = next(ast.literal_eval(n.value) for n in ast.parse(SCRIPT.read_text()).body
                  if isinstance(n,ast.Assign) and getattr(n.targets[0],"id","")=="COLORS")
    with INVENTORY.open(encoding="utf-8-sig") as f:
        samples=list(csv.DictReader(f))
    records=[]
    for row in samples:
        path=ROOT/row["path"]
        if hashlib.sha256(path.read_bytes()).hexdigest()!=row["sha256"]:
            raise ValueError(f"样本已变动 {path}")
        i=int(row["id"])
        windows=[]
        if row["roi"]:
            group="model" if row["sample"]=="主体" else "print"
            windows.append((group,tuple(map(int,row["roi"].split(",")))))
        elif i in GROUND:
            windows.append(("print_extra",GROUND[i]))
        elif i:
            windows.append(("top",(0,0,320,240)))
        windows.extend(("mixed",box) for box in MIXED.get(i,[]))
        if not windows:
            continue
        with Image.open(path) as img:
            image=np.asarray(img)
            if image.shape[0] > image.shape[1]:
                # 竖图按逆时针方向读取，与横图共用一套坐标。原始照片不变。
                image=np.rot90(image)
            for group,box in windows:
                result=metrics(image,box,colors)
                if row["roi"] and group!="mixed" and result["fill_pct"]!=int(row["fill_pct"]):
                    raise ValueError(f"与初审采样不一致 {i}")
                records.append(dict(id=i,group=group,target="背景模型" if group=="mixed" else row["label"] if not row["roi"] else row["sample"],
                                    roi=",".join(map(str,box)),**result))
    for rec in records:
        # 仅离线比较。禁止将未知区域按背景处理。
        eligible = rec["pixel_count"] >= 60 and rec.get("yellow_pct",0) >= 70
        rec["orange_probe"]=int(eligible and rec.get("warm_pct",0)>=11)
        # 探索性范围，仅作线下排序，不作为拒绝真实障碍的硬门槛。
        rec["gold_probe"]=int(eligible and 11 <= rec["warm_pct"] <= 25)
        rec["sensitive"]=int(eligible and any(
            (11 <= rec[name] <= 25) != bool(rec["gold_probe"]) for name in ("warm_lo","warm_hi")))
    return records


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("output",type=Path,help="尚不存在的 CSV 路径")
    args=ap.parse_args()
    records=screen()
    with args.output.open("x",encoding="utf-8-sig",newline="") as f:
        out=csv.DictWriter(f,list(records[0]),lineterminator="\n")
        out.writeheader()
        out.writerows(records)
    for group in ("model","print","mixed","top","print_extra"):
        subset=[r for r in records if r["group"]==group]
        print(group,len(subset),"近似通过尺寸和形状",sum(r["baseline"] for r in subset),
              "偏金窗口",sum(r["gold_probe"] for r in subset),
              "颜色敏感",[(r["id"],r["roi"]) for r in subset if r["sensitive"]])


if __name__=="__main__":
    main()
