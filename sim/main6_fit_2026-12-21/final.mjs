import {run, MAIN6} from './sim.mjs';
import fs from 'fs';
const fix = {SHARP_TIMEOUT_MS:2400, RAMP_MS:2400, CROSS_IGNORE_MS:1200, MARKER_MIN_LOOPS:24, MARKER_CONFIRM_LOOPS:40, TURN_END_LOOPS:40, START_RAMP_MS:8000};
const fitted = JSON.parse(fs.readFileSync('refined.json')).v; fitted.ARC_OUTER = 255;
const MAIN7 = {...MAIN6, ...fix, ...fitted};
fs.writeFileSync('main7_params.json', JSON.stringify(MAIN7, null, 1));
const ROBOTS = [{}, {TAU_MS:60, NOISE:15, RPM:270}, {TAU_MS:30, NOISE:5, RPM:330, SENSOR_SPOT:4}];
for (const [name, P] of [['main6', MAIN6], ['main7', MAIN7]]) for (const tr of [0,1]) {
  const rs = []; for (const rb of ROBOTS) for (const sd of [1,2,3,4,5]) rs.push(run(P, tr, sd, {robot: rb}));
  const done = rs.filter(r => r.status === 'done');
  const avg = k => (rs.reduce((a, r) => a + r[k], 0) / rs.length);
  console.log(name, 'T' + (tr + 1), `완주 ${done.length}/${rs.length}`, '시간', done.length ? (done.reduce((a, r) => a + r.t, 0) / done.length).toFixed(2) : '-', '잔회전', avg('flips').toFixed(1), '최대이탈mm', avg('offMax').toFixed(1));
}
