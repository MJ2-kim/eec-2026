import {evalS} from './tsmooth.mjs';
import {SMOOTH} from './smooth.mjs';
import fs from 'fs';
let best = JSON.parse(fs.readFileSync('smooth_fit.json')); best.v.V_BASE = 0.9;
const sc=o=>o.fails*100+o.t+0.6*o.flips+0.1*o.offMax+0.0005*o.jerk;
best.r=evalS({...SMOOTH,...best.v}); best.s=sc(best.r); console.log('start',best.s.toFixed(2),JSON.stringify(best.r));
const steps={V_MIN:0.05,W_MAX:0.5,KW:1.0,KWD:0.03,A_MAX:40,DEAD_E:0.02,REV_MAX:0.05,D_SPAN_MS:4,W_SEARCH:0.5};
for(let it=0;it<110;it++){const ks=Object.keys(steps),k=ks[Math.floor(Math.random()*ks.length)];const v={...best.v};v[k]=+(v[k]+steps[k]*(Math.random()<.5?-1:1)).toFixed(3);
  if(v[k]<=0 && k!=='DEAD_E') continue; if (v[k]<0) continue; const r=evalS({...SMOOTH,...v});const s=sc(r);if(s<best.s){best={s,r,v};console.log(it,k,v[k],s.toFixed(2),JSON.stringify(r));}}
fs.writeFileSync('smooth_fit2.json',JSON.stringify(best,null,1));console.log('BEST',JSON.stringify(best.v));
