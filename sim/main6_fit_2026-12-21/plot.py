import json,sys
from PIL import Image,ImageDraw
d=json.load(open(sys.argv[1])); tr=d['tr']
raw=open(f'track{tr}.bin','rb').read()
im=Image.frombytes('L',(1200,800),bytes(0 if b<128+30 else 245 for b in raw)).convert('RGB')
dr=ImageDraw.Draw(im)
col={'N':(0,170,0),'A':(255,140,0),'S':(220,0,0)}
pts=d['trail']
for a,b in zip(pts,pts[1:]):
    dr.line([a[0],a[1],b[0],b[1]],fill=col[b[2]],width=3)
x,y=pts[-1][0],pts[-1][1]; dr.ellipse([x-8,y-8,x+8,y+8],outline=(0,0,255),width=3)
im.save(sys.argv[2])
