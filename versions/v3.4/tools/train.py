"""按来源照片分组，交叉验证后用全部区域拟合最终模型。"""
import sys,csv,json,hashlib
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
from PIL import Image
root=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(root/"versions/v3.4/firmware/vision_uart_v2"))
from gold_v34 import features,score


def fit(data):
    X=[]; Y=[]
    for _,_,label,box,_ in data:
        for gain in (1,.95,1.05):
            for scale in (1,.85):
                img=np.clip(box*[gain*scale,scale,scale],0,255).astype(np.uint8)
                X.append(features(img));Y.append(2*label-1)
    X=np.asarray(X,dtype=float)
    mu=X.mean(0)
    sd=np.maximum(X.std(0),.08)
    a=np.column_stack(((X-mu)/sd,np.ones(len(X))))*np.array(Y)[:,None]
    def loss(w):
        return np.logaddexp(0,-a@w).sum()+.75*w@w
    result=minimize(loss,np.zeros(a.shape[1]),method="L-BFGS-B")
    assert result.success
    w=result.x[:-1]/sd
    return dict(version="3.4",weights=w.tolist(),bias=float(result.x[-1]-mu@w))


def train():
    folder=root/"调试记录"
    with next(folder.glob("2026-12-13-视觉样本清单.csv")).open(encoding="utf-8-sig") as f:
        index={r["id"]:r for r in csv.DictReader(f)}
    with (folder/"2026-12-13-v3.3颜色筛查.csv").open(encoding="utf-8-sig") as f:
        windows=list(csv.DictReader(f))
    data=[]
    for row in windows:
        i=row["id"]
        path=root/index[i]["path"]
        assert hashlib.sha256(path.read_bytes()).hexdigest()==index[i]["sha256"]
        with Image.open(path) as im:
            a=np.asarray(im)
        if a.shape[0]>a.shape[1]: a=np.rot90(a)
        h,w=a.shape[:2]
        arr=a[((np.arange(240)+.5)*h/240).astype(int)[:,None],((np.arange(320)+.5)*w/320).astype(int)]
        x,y,bw,bh=map(int,row["box"].split(","))
        data.append((int(i),row["group"],int(row["group"] in ("model","mixed")),arr[y:y+bh,x:x+bw],row))
    results=[]
    for k in range(5):
        model=fit([d for d in data if d[0]%5!=k])
        for i,group,y,box,row in data:
            if i%5==k:
                results.append(dict(id=i,group=group,box=row["box"],fold=k,label=y,baseline=int(row["baseline"]),score=score(box,model)))
    for g in sorted({d[1] for d in data}):
        batch=[d for d in results if d["group"]==g]
        print(g,len(batch),sum(d["baseline"] for d in batch),sum(d["score"]>=65 for d in batch),[(d["id"],d["score"]) for d in batch if (d["score"]>=65)!=d["label"]])
    out=Path(sys.argv[1])
    out.mkdir()
    with (out/"validation.csv").open("x",newline="") as f:
        writer=csv.DictWriter(f,list(results[0]),lineterminator="\n")
        writer.writeheader()
        writer.writerows(results)
    (out/"model.json").write_text(json.dumps(fit(data),indent=2)+"\n")


if __name__=="__main__":train()
