"""按照片分组验证，最后用全部八张训练。依赖 numpy/scipy/Pillow/scikit-learn。"""
from pathlib import Path
import json,sys
import numpy as np
from PIL import Image,ImageOps
from scipy import ndimage
from sklearn.tree import DecisionTreeClassifier

R = Path(__file__).resolve().parents[1]
V = R/'firmware/vision_uart_v2'
sys.path.insert(0,str(V))
from line_pattern import features

# 原照片像素框，正例只框独立赛道。排除边界、室内背景和立体障碍。
neg = [(290,50,1400,900),(0,614,1707,1000),(0,216,1707,1010),
       (350,130,1410,1000),(120,70,928,1700),(110,0,825,1640),
       (450,453,1490,935),(0,335,1707,1010)]
pos = {2:(1140,0,1707,620),5:(953,0,1280,620),6:(1050,1410,1280,1707),7:(0,715,445,1280)}


def blobs(gray,ratio=.58):
    # 主机近似 Maix 8 像素高的扫描带。实际板端使用 Maix find_blobs。
    for y in range(22,221,11):
        strip=gray[y-4:y+4]
        labels,_=ndimage.label(strip<=np.clip(strip.mean()*ratio,35,115),np.ones((3,3)))
        for i,box in enumerate(ndimage.find_objects(labels),1):
            if 4<=box[1].stop-box[1].start<=110:
                xs=np.where(labels[box]==i)[1]
                if len(xs)>=18:
                    yield int(xs.mean())+box[1].start,y


def collect():
    rows=[]
    for i,box in enumerate(neg,1):
        image=Image.open(R/'samples'/f'{i}.jpg').convert('L')
        for label,rect in [(0,box)]+([(1,pos[i])] if i in pos else []):
            crop=image.crop(rect)
            for angle in (0,90,180,270):
                src=crop.rotate(angle,expand=True)
                for scale in (1,1.7,2.6,3.5):
                    scaled=ImageOps.fit(src,(int(320*scale),int(240*scale)))
                    for px,py in ([(0,0)] if scale==1 else [(0,0),(.5,.5),(1,1),(0,1),(1,0)]):
                        x=int(px*(scaled.width-320))
                        y=int(py*(scaled.height-240))
                        gray=np.asarray(scaled.crop((x,y,x+320,y+240)))
                        for cx,cy in blobs(gray):
                            rows.append((i,label,*features(gray,cx,cy)))
    # 车载宽胶带及反光纹理，仅使用人工确认的赛道区域。
    for num,left,right in [(10100,130,320),(10480,73,160),(10560,75,165)]:
        img=Image.open(R/'samples'/f'raw_{num:06}.jpg').convert('L')
        for shift in range(-4,5):
            gray=np.roll(np.asarray(img),shift,axis=0)
            for x,y in blobs(gray):
                if left<x<right:
                    for dx in (-2,0,2):
                        rows.append((num,1,*features(gray,x+dx,y)))
    return np.array(rows)


def train(data):
    return DecisionTreeClassifier(max_depth=5,min_samples_leaf=12,class_weight='balanced',
                                  random_state=42).fit(data[:,2:],data[:,1])


if __name__=='__main__':
    data=collect()
    report={}
    for i in range(1,9):
        test=data[data[:,0]==i]
        clf=train(data[data[:,0]!=i])
        scores=clf.predict_proba(test[:,2:])[:,1]
        report[i]=[int((test[:,1]==0).sum()),int(((test[:,1]==0)&(scores<.25)).sum()),
                   int(test[:,1].sum()),int(((test[:,1]==1)&(scores>=.25)).sum())]
    tree=train(data).tree_
    model=[[int(tree.feature[i]),float(tree.threshold[i]),int(tree.children_left[i]),
            int(tree.children_right[i]),round(float(tree.value[i,0,1]/tree.value[i,0].sum()),6)]
           for i in range(tree.node_count)]
    (V/'line_v73.json').write_text(json.dumps(model))
    (R/'validation.json').write_text(json.dumps(report,indent=2))
    print(report,np.sum(list(report.values()),axis=0))
