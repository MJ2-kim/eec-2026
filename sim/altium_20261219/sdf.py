import numpy as np,re,sys
def read_sdf(f):
    b=open(f,'rb').read(); out={}; pos=0
    for m in re.finditer(rb'\nWave: ([^\n]+)\n',b):
        name=m.group(1).decode().strip()
        hdr_end=b.index(b'WaveExtendedDataStart\n',m.end())+len(b'WaveExtendedDataStart\n')
        n=int(re.search(rb'WavePoints: (\d+)',b[m.end():hdr_end]).group(1))
        d=np.frombuffer(b[hdr_end:hdr_end+16*n],dtype='<f8').reshape(n,2)
        out[name]=d
    return out
if __name__=='__main__':
    w=read_sdf(sys.argv[1])
    for k,v in w.items(): print(k,v.shape,v[:2].tolist(),v[-1].tolist())
