import {run, MAIN6} from './sim.mjs';
import fs from 'fs';
const [tr, out, json] = [+process.argv[2], process.argv[3], process.argv[4]];
const P = json ? {...MAIN6, ...JSON.parse(json)} : MAIN6;
const r = run(P, tr, 1, {trail: true});
fs.writeFileSync(out, JSON.stringify({tr, trail: r.trail, res: {...r, trail: undefined}}));
console.log(r.status, r.t.toFixed(2), r.x.toFixed(0), r.y.toFixed(0));
