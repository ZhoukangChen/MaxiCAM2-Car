"""在每个暗块周围量取穿过中心的黑带长度、宽度、断裂及两侧纹理。"""
import math
import numpy as np

# 在直径 56 像素的范围内沿 12 个方向采样，查表避免逐帧求三角函数。
_grid = np.arange(-28,29,2)
_dx = np.array([np.rint(_grid*math.cos(i*math.pi/12)) for i in range(12)],dtype=int)
_dy = np.array([np.rint(_grid*math.sin(i*math.pi/12)) for i in range(12)],dtype=int)


def features(gray,x,y):
    patch = gray[(_dy+y).clip(0,239),(_dx+x).clip(0,319)]
    dark = patch < min(120,max(40,int(patch.max())*0.59))
    length = dark.sum(axis=1)
    edge = (dark[:,1:] != dark[:,:-1]).sum(axis=1)
    # 真胶带多为一个连续色带，骆驼阴影的射线上常出现多次黑白交替。
    return [int(length.max()),int(length.min()),int(length.sum()),
            int((length>=26).sum()),int(edge.sum()),int(edge.max()),
            int((edge>2).sum()),int(dark[:,12:17].sum()),int(dark[:,9:20].sum()),
            int((length - np.roll(length,6)).max())]


def tape_score(gray,x,y,tree):
    f = features(gray,x,y)
    i = 0
    while True:
        k,t,l,r,p = tree[i]
        if k < 0:
            return p
        i = l if f[k] <= t else r
