import {run} from './sim.mjs';
import {SmoothFW, SMOOTH} from './smooth.mjs';
import {evalS} from './tsmooth.mjs';
import fs from 'fs';
const best = JSON.parse(fs.readFileSync('smooth_fit.json')).v;
const M7 = JSON.parse(fs.readFileSync('main7_params.json'));
const ROBOTS = [{}, {TAU_MS:60, NOISE:15, RPM:270}, {TAU_MS:30, NOISE:5, RPM:330, SENSOR_SPOT:4}];
function stats(fn){ const o={}; for (const tr of [0,1]) { const rs=[]; for (const rb of ROBOTS) for (const sd of [1,2,3,4,5]) rs.push(fn(tr,sd,rb)); const d=rs.filter(r=>r.status==='done'); const a=k=>rs.reduce((x,r)=>x+r[k],0)/rs.length;
  o['T'+(tr+1)]=`완주 ${d.length}/15 시간 ${(d.reduce((x,r)=>x+r.t,0)/Math.max(1,d.length)).toFixed(2)} 잔회전 ${a('flips').toFixed(1)} 최대이탈 ${a('offMax').toFixed(1)} 명령변화 ${a('jerk').toFixed(0)}`; } return o; }
console.log('main7', stats((tr,sd,rb)=>run(M7,tr,sd,{robot:rb})));
console.log('smooth fit(V0.99)', stats((tr,sd,rb)=>run({...SMOOTH,...best},tr,sd,{robot:rb,FW:SmoothFW})));
console.log('smooth V0.90', stats((tr,sd,rb)=>run({...SMOOTH,...best,V_BASE:0.9},tr,sd,{robot:rb,FW:SmoothFW})));
