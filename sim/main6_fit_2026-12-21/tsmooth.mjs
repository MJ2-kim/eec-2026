import {run} from './sim.mjs';
import {SmoothFW, SMOOTH} from './smooth.mjs';
import fs from 'fs';
const ROBOTS = [{}, {TAU_MS:60, NOISE:15, RPM:270}, {TAU_MS:30, NOISE:5, RPM:330, SENSOR_SPOT:4}];
export function evalS(P, seeds=[1,2,3], verbose=false) {
  let tsum=0, fl=0, om=0, n=0, fails=0, jerk=0; const per=[];
  for (const rb of ROBOTS) for (const tr of [0,1]) for (const sd of seeds) {
    const r = run(P, tr, sd, {robot: rb, FW: SmoothFW, ctl: 0.00025}); n++;
    if (r.status !== 'done') fails++; tsum += r.t; fl += r.flips; om += r.offMax; jerk += r.jerk; per.push(tr+':'+r.status[0]+r.t.toFixed(1));
  }
  const o = {score: fails*100 + tsum/n + 0.15*fl/n + 0.05*om/n, fails, t: tsum/n, flips: fl/n, offMax: om/n, jerk: jerk/n};
  if (verbose) o.per = per.join(' ');
  return o;
}
if (process.argv[1].endsWith('tsmooth.mjs')) console.log(JSON.stringify(evalS(SMOOTH, [1,2,3], true)));
