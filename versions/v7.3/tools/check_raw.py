from train import *
from line_pattern import tape_score
import csv
model=json.loads((V/'line_v73.json').read_text())
for n in [10020,10219,10519]:
    gray=np.asarray(Image.open(R/'samples'/f'raw_{n:06}.jpg').convert('L'))
    candidates=[(x,y) for x,y in blobs(gray) if x>90]
    print(n,[(x,y) for x,y in candidates if tape_score(gray,x,y,model)<.25],len(candidates))
