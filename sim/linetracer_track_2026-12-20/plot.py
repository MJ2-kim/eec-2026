import sys, math
from PIL import Image, ImageDraw
segs=[l.split() for l in open('segs.txt')]
tr=[l.split() for l in open('traj.txt')]
xs=[float(a) for s in segs for a in (s[0],s[2])]+[float(t[0]) for t in tr]
ys=[float(a) for s in segs for a in (s[1],s[3])]+[float(t[1]) for t in tr]
mnx,mxx,mny,mxy=min(xs)-50,max(xs)+50,min(ys)-50,max(ys)+50
S=900/max(mxx-mnx,mxy-mny); W=int((mxx-mnx)*S); H=int((mxy-mny)*S)
im=Image.new('RGB',(W,H),'white'); d=ImageDraw.Draw(im)
f=lambda x,y:((x-mnx)*S,(mxy-y)*S)
for s in segs: d.line([f(float(s[0]),float(s[1])),f(float(s[2]),float(s[3]))],fill=(40,40,40),width=max(2,int(18*S)))
col={'line':(0,160,0),'search':(220,0,0),'cross':(0,0,230),'stop':(150,150,150)}
for t in tr:
    x,y=f(float(t[0]),float(t[1])); d.ellipse((x-1.5,y-1.5,x+1.5,y+1.5),fill=col.get(t[2],(0,0,0)))
im.save(sys.argv[1])
