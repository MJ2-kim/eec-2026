import {run, MAIN6} from './sim.mjs';
import fs from 'fs';
const fix = {SHARP_TIMEOUT_MS:300*8, RAMP_MS:300*8, CROSS_IGNORE_MS:150*8, MARKER_MIN_LOOPS:3*8, MARKER_CONFIRM_LOOPS:5*8, TURN_END_LOOPS:5*8, START_RAMP_MS:1000*8};
const BASE = {...MAIN6, ...fix};
const ROBOTS = [{}, {TAU_MS:60, NOISE:15, RPM:270}, {TAU_MS:30, NOISE:5, RPM:330, SENSOR_SPOT:4}];
function evalP(P, seeds=[1,2,3]) {
  let tsum=0, fl=0, om=0, n=0, fails=0, worst=0;
  for (const rb of ROBOTS) for (const tr of [0,1]) for (const sd of seeds) {
    const r = run(P, tr, sd, {robot: rb}); n++;
    if (r.status !== 'done') fails++;
    tsum += r.t; fl += r.flips; om += r.offMax; worst=Math.max(worst,r.offMax);
  }
  return {score: fails*100 + tsum/n + 0.15*fl/n + 0.05*om/n, fails, t: tsum/n, flips: fl/n, offMax: om/n, worst};
}
let cur = JSON.parse(fs.readFileSync('fit_result.json'))[0].v;
let curR = evalP({...BASE, ...cur}); console.log('start', JSON.stringify(curR));
const steps = {KP:[0.02], KD:[0.25], D_SPAN_LOOPS:[4], STRAIGHT_ERR:[100], STRAIGHT_FULL:[150], SEARCH_K0:[0.1], SEARCH_K2:[0.1], SEARCH_T1:[200], SEARCH_T2:[200], SHARP_SPEED:[20], SHARP_KP:[0.03], MAX_STEP:[5], ARC_OUTER:[20], ARC_INNER:[20], SEARCH_OUTER:[20]};
const t0=Date.now();
for (let it=0; it<90; it++) {
  const k = Object.keys(steps)[Math.floor(Math.random()*Object.keys(steps).length)];
  const v = {...cur}; const d = steps[k][0]*(Math.random()<0.5?-1:1); v[k] = +(v[k]+d).toFixed(3);
  if (['D_SPAN_LOOPS','MAX_STEP'].includes(k)) v[k]=Math.max(1,Math.round(v[k]));
  if (v.SEARCH_T2 <= v.SEARCH_T1 || v.STRAIGHT_FULL <= v.STRAIGHT_ERR || v.STRAIGHT_ERR<0 || v.SEARCH_T1<0) continue;
  const r = evalP({...BASE, ...v});
  if (r.score < curR.score) { cur = v; curR = r; console.log(it, k, v[k], JSON.stringify(r)); }
}
fs.writeFileSync('refined.json', JSON.stringify({v:cur, r:curR, base: evalP(BASE), main6: evalP(MAIN6)}, null, 1));
console.log('final', JSON.stringify(cur)); console.log(JSON.stringify(curR)); console.log('sec',(Date.now()-t0)/1000);
