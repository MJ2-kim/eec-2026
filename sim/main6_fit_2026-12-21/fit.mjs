import {run, MAIN6} from './sim.mjs';
import fs from 'fs';
const fix = {SHARP_TIMEOUT_MS:300*8, RAMP_MS:300*8, CROSS_IGNORE_MS:150*8, MARKER_MIN_LOOPS:3*8, MARKER_CONFIRM_LOOPS:5*8, TURN_END_LOOPS:5*8, START_RAMP_MS:1000*8};
const BASE = {...MAIN6, ...fix};
const ROBOTS = [{}, {TAU_MS:60, NOISE:15, RPM:270}];
function evalP(P) {
  let tsum=0, fl=0, om=0, n=0, fails=0;
  for (const rb of ROBOTS) for (const tr of [0,1]) for (const sd of [1,2]) {
    const r = run(P, tr, sd, {robot: rb}); n++;
    if (r.status !== 'done') fails++;
    tsum += r.t; fl += r.flips; om += r.offMax;
  }
  const score = fails*100 + tsum/n + 0.15*fl/n + 0.05*om/n;
  return {score, fails, t: tsum/n, flips: fl/n, offMax: om/n};
}
const rnd = (a,b)=>a+Math.random()*(b-a), pick = a=>a[Math.floor(Math.random()*a.length)];
const space = () => ({
  BASE_SPEED: pick([200,215,230,245]), KP: +rnd(0.06,0.2).toFixed(3), KD: +rnd(0.5,4).toFixed(2), D_SPAN_LOOPS: pick([8,16,24,40,80]),
  STRAIGHT_ERR: pick([0,200,300,500]), STRAIGHT_FULL: pick([700,1000,1500]),
  SEARCH_OUTER: pick([140,170,200,230]), SEARCH_K0: +rnd(-0.2,0.5).toFixed(2), SEARCH_K2: +rnd(-0.8,-0.1).toFixed(2),
  SEARCH_T1: pick([0,200,400,800]), SEARCH_T2: pick([800,1200,2000]),
  SHARP_SPEED: pick([100,130,150,180]), SHARP_KP: +rnd(0.08,0.25).toFixed(3), MAX_STEP: pick([5,10,15,30,255]),
  MAX_REVERSE: pick([60,100,150]), USE_MARKERS: pick([0,1]), ARC_OUTER: pick([140,180,220]), ARC_INNER: pick([-40,0,20,60]),
});
const N = +process.argv[2] || 200;
const base = evalP(BASE); console.log('BASE(main6+timefix)', JSON.stringify(base));
const m6 = evalP(MAIN6); console.log('MAIN6', JSON.stringify(m6));
let best = []; const t0 = Date.now();
for (let k=0;k<N;k++) {
  const v = space(); if (v.SEARCH_T2 <= v.SEARCH_T1) v.SEARCH_T2 = v.SEARCH_T1 + 400; if (v.STRAIGHT_FULL <= v.STRAIGHT_ERR) v.STRAIGHT_FULL = v.STRAIGHT_ERR + 500;
  const r = evalP({...BASE, ...v}); best.push({...r, v});
}
best.sort((a,b)=>a.score-b.score);
fs.writeFileSync('fit_result.json', JSON.stringify(best.slice(0,30),null,1));
for (const b of best.slice(0,8)) console.log(b.score.toFixed(2), b.fails, b.t.toFixed(2), b.flips.toFixed(1), b.offMax.toFixed(1), JSON.stringify(b.v));
console.log('sec', (Date.now()-t0)/1000);
