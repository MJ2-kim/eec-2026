// main6 포팅 시뮬레이터 (팀 시뮬레이터 code/main2/sim 의 트랙·물리를 그대로 쓰고, 펌웨어만 main6 로직으로 교체)
import fs from 'fs';
const MAP_W = 1200, MAP_H = 800, DRAWN_W = 15, CENTER = 3000;
export const TRACKS = [
  {name: 'T1 마커', start: {x: 520, y: 73, dir: -1}, cross: false},
  {name: 'T2 교차로', start: {x: 850, y: 58, dir: 1}, cross: true},
];
const SDF = [0, 1].map(k => new Uint8Array(fs.readFileSync(new URL(`./track${k}.bin`, import.meta.url))));

export const ROBOT = {WHEEL_D: 34, RPM: 300, WHEEL_BASE: 106, SENSOR_PITCH: 11.7, SENSOR_FWD: 40, TAU_MS: 40,
  PWM_HZ: 7812, DRIVER_DELAY_US: 0, DEADBAND: 30, LINE_W: 15, NOISE: 8, SENSOR_SPOT: 6};

// main6 값 (코드 그대로, 시간은 "실제 x 8")
export const MAIN6 = {BASE_SPEED: 230, KP: 0.12, KD: 2.0, STRAIGHT_ERR: 500, STRAIGHT_FULL: 1000, D_SPAN_LOOPS: 16,
  SHARP_SPEED: 150, SHARP_KP: 0.12, SHARP_KD: 0.8, SHARP_TIMEOUT_MS: 300, RAMP_MS: 300,
  SEARCH_OUTER: 200, SEARCH_K0: 0.3, SEARCH_K1: 0.0, SEARCH_K2: -0.5, SEARCH_T1: 400, SEARCH_T2: 1200, SEARCH_SKIP_ERR: 2000,
  LOST_HOLD_MS: 40, CROSS_MIN_WIDTH: 5, SPIN_STOP_MS: 12000, ARC_OUTER: 180, ARC_INNER: 20, ARC_STOP_MS: 8000,
  SIDE_TRUST_ERR: 1500, DARK_TH: 500, LINE_MAX_WIDTH: 2, MARKER_MIN_LOOPS: 3, MARKER_CONFIRM_LOOPS: 5, CROSS_IGNORE_MS: 150,
  CROSS_HOLD_MS: 1200, TURN_START_ERR: 1500, TURN_END_ERR: 500, TURN_END_LOOPS: 5, START_RAMP_MS: 1000,
  MAX_REVERSE: 100, MAX_STEP: 15, KEEP_DIFF: 1, USE_MARKERS: 1, ARC_AFTER_MARKER: 1};

function mulberry32(a) { return () => { a |= 0; a = a + 0x6D2B79F5 | 0; let t = Math.imul(a ^ a >>> 15, 1 | a); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }

class Main6FW {
  // rule: 'cross' = 교차로 트랙 규칙, 'nocross' = 마커 트랙 규칙, 'off'
  constructor(p, rule) {
    this.p = p; this.rule = rule;
    Object.assign(this, {lastPos: CENTER, mode: 'N', turnDir: 0, spinDir: 1, spinArc: false, armTime: 0, spinStart: 0, rampStart: 0,
      rampActive: false, turnStarted: false, endLoops: 0, evSide: 0, evLoops: 0, evStartPos: CENTER, evIsCorner: false,
      goodPos: CENTER, crossUntil: 0, crossHoldUntil: 0, pendSide: 0, pendLoops: 0, stopped: false,
      lostOn: false, lostStart: 0, lostHint: 0, prevL: 0, prevR: 0, runStart: 0, startRampOn: true, errIdx: 0});
    this.eh = new Array(p.D_SPAN_LOOPS).fill(0);
  }
  wpos(sv, a, b) { a = Math.max(a, 0); b = Math.min(b, 6); let w = 0, s = 0; for (let i = a; i <= b; i++) if (sv[i] > 50) { w += sv[i] * i * 1000; s += sv[i]; } return s ? Math.trunc(w / s) : this.lastPos; }
  analyze(sv, ms) {
    const p = this.p, s = {found: false, pos: this.lastPos, ext: 0};
    const ref = Math.trunc((this.lastPos + 500) / 1000);
    let bA = -1, bB = -1, bD = 127, i = 0;
    while (i < 7) { if (sv[i] > p.DARK_TH) { const a = i; while (i < 7 && sv[i] > p.DARK_TH) i++; const b = i - 1, d = ref < a ? a - ref : ref > b ? ref - b : 0; if (d < bD) { bD = d; bA = a; bB = b; } } else i++; }
    if (bA < 0) return s;
    s.found = true;
    const W = p.LINE_MAX_WIDTH, width = bB - bA + 1;
    if (this.rule === 'cross' && width >= p.CROSS_MIN_WIDTH) { s.ext = 2; s.pos = this.lastPos; }
    else if (width <= W) s.pos = this.wpos(sv, bA - 1, bB + 1);
    else {
      const le = ref - bA, ri = bB - ref;
      if ((bA === 0 && bB === 6) || (le >= W && ri >= W)) {
        if (this.rule === 'nocross') s.pos = this.wpos(sv, bA - 1, bB + 1); else { s.ext = 2; s.pos = this.lastPos; }
      } else if (ri > le) { s.ext = 1; s.pos = this.wpos(sv, bA - 1, bA + W - 1); }
      else if (le > ri) { s.ext = -1; s.pos = this.wpos(sv, bB - W + 1, bB + 1); }
      else s.pos = this.wpos(sv, bA - 1, bB + 1);
    }
    if (s.ext === 2) { this.crossUntil = ms + p.CROSS_IGNORE_MS; this.crossHoldUntil = ms + p.CROSS_HOLD_MS; }
    let nd = 0; for (let j = 0; j < 7; j++) if (sv[j] > p.DARK_TH) nd++;
    if (s.ext === 0) { if (nd === width) this.goodPos = s.pos; }
    else if (s.ext === 2 || ms < this.crossUntil || Math.abs(s.pos - this.goodPos) > 1000) s.pos = this.goodPos;
    this.lastPos = s.pos;
    return s;
  }
  resetD(e) { this.eh.fill(e); }
  lim(t, k) {
    const p = this.p;
    if (t < -p.MAX_REVERSE) t = -p.MAX_REVERSE;
    if (t === 0) { this[k] = 0; return 0; }
    let d = t - this[k]; d = Math.max(-p.MAX_STEP, Math.min(p.MAX_STEP, d)); this[k] += d; return this[k];
  }
  setMotors(l, r, ms) {
    l = this.lim(l, 'prevL'); r = this.lim(r, 'prevR');
    if (this.startRampOn) { const t = ms - this.runStart; if (t >= this.p.START_RAMP_MS) this.startRampOn = false; else { l = Math.trunc(l * t / this.p.START_RAMP_MS); r = Math.trunc(r * t / this.p.START_RAMP_MS); } }
    return [Math.max(-255, Math.min(255, l)), Math.max(-255, Math.min(255, r))];
  }
  pdOut(l, r, ms) {
    if (this.p.KEEP_DIFF) {
      if (l > 255) { r -= l - 255; l = 255; } else if (l < -255) { r += -255 - l; l = -255; }
      if (r > 255) { l -= r - 255; r = 255; } else if (r < -255) { l += -255 - r; r = -255; }
    }
    return this.setMotors(l, r, ms);
  }
  drivePD(pos, base, kp, kd, ms) {
    const p = this.p, e = pos - CENTER, old = this.eh[this.errIdx];
    this.eh[this.errIdx] = e; this.errIdx = (this.errIdx + 1) % p.D_SPAN_LOOPS;
    const ae = Math.abs(e);
    let g = 1; if (ae <= p.STRAIGHT_ERR) g = 0; else if (ae < p.STRAIGHT_FULL) g = (ae - p.STRAIGHT_ERR) / (p.STRAIGHT_FULL - p.STRAIGHT_ERR);
    const c = Math.trunc(g * kp * e + kd * (e - old));
    return this.pdOut(base + c, base - c, ms);
  }
  base(ms) { const p = this.p; if (!this.rampActive) return p.BASE_SPEED; const t = ms - this.rampStart; if (t >= p.RAMP_MS) { this.rampActive = false; return p.BASE_SPEED; } return p.SHARP_SPEED + Math.trunc((p.BASE_SPEED - p.SHARP_SPEED) * t / p.RAMP_MS); }
  arm(d, ms) { Object.assign(this, {mode: 'A', turnDir: d, armTime: ms, turnStarted: false, endLoops: 0}); }
  startSpin(d, ms, arc) { if (this.dbg) this.dbg.push({ms, d, arc, lostHint: this.lostHint, lastPos: this.lastPos, turnDir: this.turnDir, mode: this.mode}); Object.assign(this, {mode: 'S', spinDir: d, spinArc: arc, spinStart: ms}); if (!arc && Math.abs(this.lastPos - CENTER) > this.p.SEARCH_SKIP_ERR) this.spinStart = ms - this.p.SEARCH_T1; }
  spinMotors(ms) {
    const p = this.p, d = this.spinDir;
    if (this.spinArc) return d > 0 ? this.setMotors(p.ARC_OUTER, p.ARC_INNER, ms) : this.setMotors(p.ARC_INNER, p.ARC_OUTER, ms);
    const t = ms - this.spinStart; let k;
    if (t < p.SEARCH_T1) k = p.SEARCH_K0 + (p.SEARCH_K1 - p.SEARCH_K0) * t / p.SEARCH_T1;
    else if (t < p.SEARCH_T2) k = p.SEARCH_K1 + (p.SEARCH_K2 - p.SEARCH_K1) * (t - p.SEARCH_T1) / (p.SEARCH_T2 - p.SEARCH_T1);
    else k = p.SEARCH_K2;
    const inner = Math.trunc(p.SEARCH_OUTER * k);
    return d > 0 ? this.setMotors(p.SEARCH_OUTER, inner, ms) : this.setMotors(inner, p.SEARCH_OUTER, ms);
  }
  toNormal(ms) { this.mode = 'N'; this.rampStart = ms; this.rampActive = true; }
  step(sv, ms, ev) {
    const p = this.p, s = this.analyze(sv, ms);
    let mk = 0, ch = 0;
    if (this.pendSide) {
      if (!s.found) { ch = this.pendSide; this.pendSide = 0; }
      else if (s.ext === 0) { if (++this.pendLoops >= p.MARKER_CONFIRM_LOOPS) { mk = this.pendSide; this.pendSide = 0; } }
      else this.pendSide = 0;
    }
    if (ms < this.crossUntil || (this.rule === 'cross' && ms < this.crossHoldUntil)) { this.evSide = 0; this.evLoops = 0; this.evIsCorner = false; }
    else if (s.found && (s.ext === -1 || s.ext === 1)) {
      if (this.evSide === s.ext) { if (this.evLoops < 255) this.evLoops++; }
      else { this.evSide = s.ext; this.evLoops = 1; this.evStartPos = s.pos; this.evIsCorner = this.mode === 'A' && s.ext === this.turnDir; }
    } else if (this.evSide !== 0) {
      if (!s.found) ch = this.evSide;
      else if (!this.evIsCorner && s.ext === 0 && this.evLoops >= p.MARKER_MIN_LOOPS && Math.abs(s.pos - this.evStartPos) <= 1000) { this.pendSide = this.evSide; this.pendLoops = 0; }
      this.evSide = 0; this.evLoops = 0; this.evIsCorner = false;
    }
    if (this.rule === 'cross') { if (mk < 0) mk = 0; if (ch > 0) ch = 0; }
    if (mk) ev.markers++;
    const crossHold = this.rule === 'cross' && ms < this.crossHoldUntil;
    if (s.found) this.lostOn = false; else if (!this.lostOn) { this.lostOn = true; this.lostStart = ms; this.lostHint = ch; }
    const lostShort = this.lostOn && (ms - this.lostStart < p.LOST_HOLD_MS);
    if (this.mode === 'N') {
      if (!s.found && crossHold) { const b = this.base(ms); return this.setMotors(b, b, ms); }
      if (!s.found && lostShort) return this.drivePD(this.lastPos, this.base(ms), p.KP, p.KD, ms);
      if (!s.found) { const d = this.lostHint || (this.lastPos >= CENTER ? 1 : -1); this.startSpin(d, ms, false); ev.spins++; return this.spinMotors(ms); }
      if (this.rule === 'cross' && (s.ext === 2 || (crossHold && s.ext !== 0))) { const b = this.base(ms); return this.setMotors(b, b, ms); }
      if (p.USE_MARKERS && mk) { this.arm(-mk, ms); return this.drivePD(s.pos, p.SHARP_SPEED, p.SHARP_KP, p.SHARP_KD, ms); }
      return this.drivePD(s.pos, this.base(ms), p.KP, p.KD, ms);
    }
    if (this.mode === 'A') {
      if (!s.found && crossHold) return this.setMotors(p.SHARP_SPEED, p.SHARP_SPEED, ms);
      if (!s.found && lostShort) return this.drivePD(this.lastPos, p.SHARP_SPEED, p.SHARP_KP, p.SHARP_KD, ms);
      if (!s.found) {
        let d = this.turnDir; const le = this.lastPos - CENTER;
        if (this.lostHint) d = this.lostHint; else if (le > p.SIDE_TRUST_ERR) d = 1; else if (le < -p.SIDE_TRUST_ERR) d = -1;
        this.startSpin(d, ms, !!p.ARC_AFTER_MARKER); ev.spins++; return this.spinMotors(ms);
      }
      if (mk) this.arm(-mk, ms);
      const e = s.pos - CENTER;
      if (this.turnDir * e > p.TURN_START_ERR || s.ext === this.turnDir) this.turnStarted = true;
      if (this.turnStarted && Math.abs(e) < p.TURN_END_ERR) { if (this.endLoops < 255) this.endLoops++; } else this.endLoops = 0;
      if (this.endLoops >= p.TURN_END_LOOPS || ms - this.armTime > p.SHARP_TIMEOUT_MS) { this.toNormal(ms); return this.drivePD(s.pos, this.base(ms), p.KP, p.KD, ms); }
      return this.drivePD(s.pos, p.SHARP_SPEED, p.SHARP_KP, p.SHARP_KD, ms);
    }
    if (s.found) { this.resetD(s.pos - CENTER); const wasArc = this.spinArc; this.toNormal(ms); if (!wasArc) this.rampActive = false; return this.drivePD(s.pos, this.base(ms), p.KP, p.KD, ms); }
    if (ms - this.spinStart > (this.spinArc ? p.ARC_STOP_MS : p.SPIN_STOP_MS)) { this.stopped = true; return [0, 0]; }
    return this.spinMotors(ms);
  }
}

// 한 바퀴. 결과: status, t(초), 지표들
export function run(fwP, trackIdx, seed, opts = {}) {
  const R = {...ROBOT, ...(opts.robot || {})}, tr = TRACKS[trackIdx], sdf = SDF[trackIdx], START = tr.start;
  const rule = opts.rule || (tr.cross ? 'cross' : 'nocross');
  const sdAt = (x, y) => { if (x < 0 || y < 0 || x >= MAP_W - 1 || y >= MAP_H - 1) return 40; const x0 = x | 0, y0 = y | 0, fx = x - x0, fy = y - y0, i = y0 * MAP_W + x0;
    const q = (sdf[i] * (1 - fx) + sdf[i + 1] * fx) * (1 - fy) + (sdf[i + MAP_W] * (1 - fx) + sdf[i + MAP_W + 1] * fx) * fy; return (q - 128) / 4; };
  const rng = mulberry32(seed * 7919 + 13), fw = opts.FW ? new opts.FW(fwP, rule) : new Main6FW(fwP, rule); if (opts.dbg) fw.dbg = [];
  let x = START.x - START.dir * (R.SENSOR_FWD + 30), y = START.y, th = START.dir > 0 ? 0 : Math.PI;
  let vl = 0, vr = 0, t = 0, odo = 0, status = 'run', stopT = null, cmd = [0, 0];
  const vmax = R.RPM / 60 * Math.PI * R.WHEEL_D, thr = (R.LINE_W - DRAWN_W) / 2, sv = [0, 0, 0, 0, 0, 0, 0];
  const ev = {markers: 0, spins: 0};
  const CTL = opts.ctl || 0.00025, DT = 0.000125, LIMIT = 90;
  let nextCtl = 0, prevW = 0, wSignFlips = 0, wAbsSum = 0, cmdJerk = 0, prevDiff = 0, offSum = 0, offMax = 0, nS = 0;
  const loss = 255 * (R.DRIVER_DELAY_US || 0) * 1e-6 * R.PWM_HZ;
  const wheel = (v, c, dt) => { const a = Math.max(0, Math.abs(c) - loss); const eff = a <= R.DEADBAND ? 0 : (a - R.DEADBAND) / (255 - R.DEADBAND);
    const tgt = Math.sign(c) * eff * vmax, tau = (c === 0 ? 3 : 1) * R.TAU_MS / 1000; return v + (tgt - v) * Math.min(1, dt / tau); };
  const trail = []; let nextTr = 0;
  while (status === 'run') {
    if (opts.trail && t >= nextTr) { trail.push([x, y, fw.mode]); nextTr += 0.01; }
    if (t >= nextCtl) {
      const c = Math.cos(th), s = Math.sin(th);
      for (let i = 0; i < 7; i++) {
        const lat = (i - 3) * R.SENSOR_PITCH, sx = x + R.SENSOR_FWD * c - lat * s, sy = y + R.SENSOR_FWD * s + lat * c;
        const e = sdAt(sx, sy) - thr, frac = Math.min(1, Math.max(0, 0.5 - e / R.SENSOR_SPOT));
        let raw = Math.round(1000 - 800 * frac + (rng() * 2 - 1) * R.NOISE); raw = Math.min(1023, Math.max(0, raw));
        let v = Math.trunc((raw - 200) * 1000 / 800); v = Math.min(1000, Math.max(0, v)); sv[i] = 1000 - v;
      }
      const ms = opts.FW ? Math.floor(t * 1e6) : 40000 + Math.floor(t * 1000 * 8);
      if (t === 0) fw.runStart = ms;
      cmd = fw.step(sv, ms, ev);
      const diff = cmd[0] - cmd[1]; cmdJerk += Math.abs(diff - prevDiff); prevDiff = diff;
      nextCtl += CTL;
    }
    vl = wheel(vl, cmd[0], DT); vr = wheel(vr, cmd[1], DT);
    const v = (vl + vr) / 2, w = (vl - vr) / R.WHEEL_BASE, px = x;
    x += v * Math.cos(th) * DT; y += v * Math.sin(th) * DT; th += w * DT; odo += Math.abs(v) * DT; t += DT;
    // 잔회전 지표: 각속도 부호가 바뀌는 횟수 (|w| > 0.5 rad/s 일 때만)
    if (Math.abs(w) > 0.5) { const sg = Math.sign(w); if (prevW && sg !== prevW) wSignFlips++; prevW = sg; }
    wAbsSum += Math.abs(w) * DT;
    const off = Math.max(0, sdAt(x, y) + DRAWN_W / 2); offSum += off; offMax = Math.max(offMax, off); nS++;
    if (odo > 2500 && (START.dir < 0 ? px > START.x && x <= START.x : px < START.x && x >= START.x) && Math.abs(y - START.y) < 60) status = 'done';
    else if (fw.stopped) { if (stopT === null) stopT = t; else if (t - stopT > 0.3) status = 'stop'; }
    else if (x < -60 || x > MAP_W + 60 || y < -60 || y > MAP_H + 60) status = 'out';
    else if (t > LIMIT) status = 'limit';
    if (!fw.stopped) stopT = null;
  }
  return {dbg: fw.dbg, trail, x, y, th, mode: fw.mode, status, t, odo, flips: wSignFlips, turnSum: wAbsSum, jerk: cmdJerk / Math.max(t, 0.1), offAvg: offSum / nS, offMax, markers: ev.markers, spins: ev.spins};
}
