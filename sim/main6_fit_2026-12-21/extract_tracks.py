# 팀 시뮬레이터(code/main2/sim/linetracer_sim.html)에서 트랙 거리장 PNG를 꺼내 track0.bin, track1.bin으로 저장
import re,base64,io,sys
from PIL import Image
s=open(sys.argv[1] if len(sys.argv)>1 else '../../code/main2/sim/linetracer_sim.html',encoding='utf-8').read()
for k,u in enumerate(re.findall(r'"data:image/png;base64,([^"]+)"',s)):
    open(f'track{k}.bin','wb').write(Image.open(io.BytesIO(base64.b64decode(u))).convert('RGBA').tobytes()[0::4])
