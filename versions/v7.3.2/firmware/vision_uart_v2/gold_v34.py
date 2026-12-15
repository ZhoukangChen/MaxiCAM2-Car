"""候选框内等间距取样，训练和板端共享 RGB 特征。"""
import numpy as np
import math


def features(rgb):
    h,w = rgb.shape[:2]
    sample = rgb[(((np.arange(24)+.5)*h/24).astype(int))[:,None],
                 ((np.arange(24)+.5)*w/24).astype(int)].astype(np.float32)
    r,g,b = sample.transpose(2,0,1)
    warm=(r-g)/(r+g+1)
    sat=(g-b)/(g+b+1)
    mask=(r>b+25)&(g>b+15)&(r>60)
    gold=mask&(warm>.10)&(warm<.30)
    x=warm[mask]
    if not x.size:
        x=np.zeros(1)
    return [mask.mean(),gold.mean(),gold[15:].mean(),gold[:9].mean(),
            (warm>.32).mean(),(b>r+20).mean(),np.median(x),np.std(x),
            np.mean(np.abs(x-.16)),np.mean(sat),np.std(g[mask]) / 64 if mask.any() else 0,
            min(2,h/w),np.mean(np.any(gold,axis=1)),np.mean(gold.sum(axis=1)>10)]


def score(rgb,model):
    z=sum(float(x)*w for x,w in zip(features(rgb),model["weights"]))+model["bias"]
    return int(round(100/(1+math.exp(-max(-30,min(30,z))))))
