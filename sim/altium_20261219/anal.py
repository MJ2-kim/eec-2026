import numpy as np, sys
sys.path.insert(0,'.')
from sdf import read_sdf
D='/mnt/user-data/uploads/altium_재실행_20261217/spec_1218/'
def L(c):
    w=read_sdf(D+f'case_{c}.sdf'); o={}
    m={'a':'v(netc5_2)','b':'v(netc5_1)','vm':'v(netc3_2)','vms':'v(netvms)','ld':'v(netld)','gla':'v(netnmos2_2)','glb':'v(netnmos3_2)','gha':'v(netd21_1)','ghb':'v(netd22_1)','dir':'v(netr2_1)','pwm':'v(netr6_2)'}
    for k,n in m.items():
        if n in w: o[k]=w[n]
    return o
def at(o,k,t): d=o[k]; return float(np.interp(t,d[:,0],d[:,1]))
def first(o,k,cond,after=3e-3):
    d=o[k]; i=np.where((d[:,0]>after)&cond(d[:,1]))[0]; return d[i[0],0] if len(i) else None
R={}
o=L('A')
R['A']=dict(before=at(o,'a',2.9e-3)-at(o,'b',2.9e-3), t70=at(o,'a',3.07e-3)-at(o,'b',3.07e-3), vm_min=o['vm'][o['vm'][:,0]>3e-3,1].min(),
  ha_off=first(o,'gha',lambda v:v<9.3), lb_off=first(o,'glb',lambda v:v<1.9), la_on=first(o,'gla',lambda v:v>1.9), hb_on=first(o,'ghb',lambda v:v>9.3),
  a_fall=first(o,'a',lambda v:v<3.7), b_rise=first(o,'b',lambda v:v>3.7))
o=L('B'); d=o['a']; seg=(d[:,0]>3.1e-3)&(d[:,0]<5.5e-3)&(d[:,1]>0.5)
p=np.polyfit(d[seg,0],np.log(d[seg,1]),1)
R['B']=dict(a_3=at(o,'a',3.0e-3),a_335=at(o,'a',3.35e-3),tau_ms=-1/p[0]*1e3,a_peak=d[d[:,0]>3e-3,1].max(),b_end=at(o,'b',5.9e-3),a_end=at(o,'a',5.9e-3))
for c in ['C1','C2']:
    o=L(c); a=o['a']; b=o['b']; ma=a[:,0]>1.064e-3; mb=b[:,0]>1.064e-3
    im=(np.interp(b[:,0],a[:,0],a[:,1])-np.interp(b[:,0],o['ld'][:,0],o['ld'][:,1]))/1e-3
    pw=np.interp(b[:,0],o['pwm'][:,0],o['pwm'][:,1])
    off=mb&(pw<1)
    # time-weighted mean current
    t=b[mb,0]; I=im[mb]; imean=np.trapezoid(I,t)/(t[-1]-t[0])
    R[c]=dict(vppA=np.ptp(a[ma,1]),vppB=np.ptp(b[mb,1]),Bmax=b[mb,1].max(),Bmin=b[mb,1].min(),B_off_med=float(np.median(b[off,1])),Imean=imean,Imax=I.max())
for c in ['D1','D2']:
    o=L(c)
    def I(t): return (at(o,'a',t)-at(o,'ld',t))/1e-3
    vm=o['vm']; i=np.where((vm[:,0]>3e-3)&(vm[:,1]<7.0))[0]
    R[c]=dict(diff70=at(o,'a',3.07e-3)-at(o,'b',3.07e-3), hi240=at(o,'b',3.24e-3), lo350=at(o,'a',3.35e-3),
      vm_drop_start=(vm[i[0],0]-3e-3)*1e3 if len(i) else None, vm_min=vm[vm[:,0]>3e-3,1].min(), vm_end=at(o,'vm',5.99e-3),
      diff_end=at(o,'a',5.99e-3)-at(o,'b',5.99e-3), I_before=I(2.9e-3), I_peak=max(abs(I(t)) for t in np.linspace(3e-3,6e-3,600)), I_end=I(5.99e-3))
    # time VM reaches within 0.5V of its minimum
    j=np.where((vm[:,0]>3e-3)&(vm[:,1]<vm[vm[:,0]>3e-3,1].min()+0.3))[0]; R[c]['t_to_min_ms']=(vm[j[0],0]-3e-3)*1e3
for k,v in R.items(): print(k,{a:(round(b,4) if isinstance(b,float) else b) for a,b in v.items()})
import json; json.dump(R,open('altium_results.json','w'),indent=1,default=float)
