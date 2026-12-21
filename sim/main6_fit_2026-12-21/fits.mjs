import {evalS} from './tsmooth.mjs';
import {SMOOTH} from './smooth.mjs';
import fs from 'fs';
const rnd=(a,b)=>a+Math.random()*(b-a), pick=a=>a[Math.floor(Math.random()*a.length)];
const sp=()=>({V_BASE:+rnd(0.75,0.98).toFixed(2), V_MIN:+rnd(0.3,0.7).toFixed(2), W_MAX:+rnd(6,12).toFixed(1), KW:+rnd(3,14).toFixed(1), KWD:+rnd(0,0.4).toFixed(3),
  D_SPAN_MS:pick([2,4,8,16]), A_MAX:pick([40,80,120,200,400]), DEAD_E:pick([0,0.03,0.06,0.1]), REV_MAX:pick([0.2,0.35,0.5,0.7]),
  LOST_HOLD_MS:pick([3,8,15]), V_SEARCH:+rnd(0.3,0.7).toFixed(2), W_SEARCH:+rnd(5,12).toFixed(1)});
const sc=o=>o.score+0.0005*o.jerk;
let best={v:{}, r:evalS(SMOOTH)}; best.s=sc(best.r); console.log('start',JSON.stringify(best.r));
const N=+process.argv[2]||150, t0=Date.now(), all=[];
for(let k=0;k<N;k++){const v=sp(); if(v.V_MIN>v.V_BASE) v.V_MIN=v.V_BASE-0.1; const r=evalS({...SMOOTH,...v}); const s=sc(r); all.push({s,r,v}); if(s<best.s){best={s,r,v};console.log(k,s.toFixed(2),JSON.stringify(r),JSON.stringify(v));}}
// refine
const steps={V_BASE:0.03,V_MIN:0.05,W_MAX:0.5,KW:0.7,KWD:0.03,A_MAX:20,DEAD_E:0.02,REV_MAX:0.05,V_SEARCH:0.05,W_SEARCH:0.5};
for(let it=0;it<80;it++){const ks=Object.keys(steps),k=ks[Math.floor(Math.random()*ks.length)];const v={...best.v};v[k]=+((v[k]??SMOOTH[k])+steps[k]*(Math.random()<.5?-1:1)).toFixed(3);
  if(v[k]<0) continue; if((v.V_BASE??SMOOTH.V_BASE)>1) continue; const r=evalS({...SMOOTH,...v});const s=sc(r);if(s<best.s){best={s,r,v};console.log('r',it,k,v[k],s.toFixed(2),JSON.stringify(r));}}
fs.writeFileSync('smooth_fit.json',JSON.stringify(best,null,1));console.log('BEST',JSON.stringify(best));console.log('sec',(Date.now()-t0)/1000);
