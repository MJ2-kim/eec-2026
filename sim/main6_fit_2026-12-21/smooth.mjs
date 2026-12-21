// smooth 펌웨어 (각속도 명령 방식) - C++ main8.ino 와 1:1로 맞춘 JS 판
// 시간 단위: us (실제). 제어 주기 1 ms
export const SMOOTH = {
  V_BASE: 0.85,       // 직선 속도 (최대 속도 대비)
  V_MIN: 0.45,        // 가장 급한 곡선에서의 속도
  W_MAX: 9.0,         // 각속도 명령 최대 (rad/s)
  KW: 7.0,            // 오차(-1~1) -> 각속도 (rad/s)
  KWD: 0.10,          // 오차 변화율(1/s) -> 각속도
  D_SPAN_MS: 4,       // 오차 변화율 계산 간격
  A_MAX: 120,         // 각가속도 제한 (rad/s^2)
  DEAD_E: 0.05,       // 이 안쪽 오차는 P를 0으로 (직진)
  REV_MAX: 0.5,       // 안쪽 바퀴 역회전 최대 (최대 속도 대비)
  LOST_HOLD_MS: 8,    // 선이 이만큼 안 보여도 그대로 진행
  V_SEARCH: 0.5, W_SEARCH: 8.0, SEARCH_ANG: 2.4, SEARCH_MS: 1500,   // 선 찾기: 속도, 각속도, 최대 회전각(rad), 시간
  CROSS_W: 5, CROSS_HOLD_MS: 120,   // 교차로 트랙: 검정 5개 이상 = 교차로, 이 시간 동안 직진
  DARK_TH: 500, FAINT_TH: 300, DB: 30, START_RAMP_MS: 400,
  WHEEL_BASE: 106, VMAX: 534,   // mm, mm/s (300 RPM, 34 mm 바퀴)
};
const CENTER = 3000;
export class SmoothFW {
  constructor(p, rule) {
    this.p = p; this.rule = rule;
    Object.assign(this, {lastPos: CENTER, lastSide: 1, w: 0, lastLoop: -1, cmd: [0, 0], hist: [], lostSince: -1, searching: false,
      searchDir: 1, searchAng: 0, searchStart: 0, crossUntil: -1, runStart: 0, stopped: false, wideSide: 0, mode: 'N'});
  }
  wpos(sv, a, b) { a = Math.max(a, 0); b = Math.min(b, 6); let w = 0, s = 0; for (let i = a; i <= b; i++) if (sv[i] > 50) { w += sv[i] * i * 1000; s += sv[i]; } return s ? Math.trunc(w / s) : this.lastPos; }
  // 선 위치. 반환: {found, pos, cross}
  line(sv, us) {
    const p = this.p, ref = Math.trunc((this.lastPos + 500) / 1000);
    let bA = -1, bB = -1, bD = 127, i = 0;
    while (i < 7) { if (sv[i] > p.DARK_TH) { const a = i; while (i < 7 && sv[i] > p.DARK_TH) i++; const b = i - 1, d = ref < a ? a - ref : ref > b ? ref - b : 0; if (d < bD) { bD = d; bA = a; bB = b; } } else i++; }
    if (bA < 0) {   // 흐린 선 (두 센서 사이)
      let m = 0; for (let j = 1; j < 7; j++) if (sv[j] > sv[m]) m = j;
      if (sv[m] > p.FAINT_TH) return {found: true, pos: this.wpos(sv, m - 1, m + 1), cross: false};
      return {found: false, pos: this.lastPos, cross: false};
    }
    const width = bB - bA + 1;
    if (width >= p.CROSS_W) {
      if (this.rule === 'cross') { this.crossUntil = us + p.CROSS_HOLD_MS * 1000; return {found: true, pos: this.lastPos, cross: true}; }
      return {found: true, pos: this.wpos(sv, bA - 1, bB + 1), cross: false};
    }
    if (width <= 2) return {found: true, pos: this.wpos(sv, bA - 1, bB + 1), cross: false};
    // 3~4개: 한쪽으로 넓어짐 (마커/코너). 넓어진 쪽을 기억하고, 위치는 반대쪽 끝 2개로
    const le = ref - bA, ri = bB - ref;
    if (ri > le) { this.wideSide = 1; return {found: true, pos: this.wpos(sv, bA - 1, bA + 1), cross: false}; }
    if (le > ri) { this.wideSide = -1; return {found: true, pos: this.wpos(sv, bB - 1, bB + 1), cross: false}; }
    return {found: true, pos: this.wpos(sv, bA - 1, bB + 1), cross: false};
  }
  toPwm(f) { const a = Math.abs(f); if (a < 0.005) return 0; return Math.sign(f) * Math.min(255, Math.round(this.p.DB + a * (255 - this.p.DB))); }
  step(sv, us, ev) {
    const p = this.p;
    if (this.lastLoop >= 0 && us - this.lastLoop < 1000) return this.cmd;
    const dt = this.lastLoop < 0 ? 0.001 : (us - this.lastLoop) / 1e6; this.lastLoop = us;
    const L = this.line(sv, us);
    let wRef, v;
    if (L.found) {
      this.lostSince = -1;
      if (this.searching) { this.searching = false; }
      if (!L.cross) this.lastPos = L.pos;
      const e = L.cross || us < this.crossUntil ? 0 : (this.lastPos - CENTER) / 3000;
      if (Math.abs(e) > 0.15) this.lastSide = Math.sign(e);
      this.hist.push(e); const n = Math.max(1, p.D_SPAN_MS); if (this.hist.length > n + 1) this.hist.shift();
      const de = (e - this.hist[0]) / (n * 0.001);
      const eP = Math.abs(e) <= p.DEAD_E ? 0 : e - Math.sign(e) * p.DEAD_E;
      wRef = p.KW * eP + p.KWD * de;
      this.mode = 'N';
    } else {
      if (this.lostSince < 0) { this.lostSince = us; this.lostSide = this.wideSide || this.lastSide; }
      if (!this.searching && us - this.lostSince < p.LOST_HOLD_MS * 1000) { wRef = this.w; }
      else {
        if (!this.searching) { this.searching = true; this.searchDir = this.lostSide; this.searchAng = 0; this.searchStart = us; ev.spins++; }
        this.mode = 'S';
        if (Math.abs(this.searchAng) > p.SEARCH_ANG || us - this.searchStart > p.SEARCH_MS * 1000) { this.stopped = true; this.cmd = [0, 0]; return this.cmd; }
        wRef = this.searchDir * p.W_SEARCH;
      }
    }
    if (L.found || !this.searching) this.wideSide = L.found ? this.wideSide : this.wideSide;
    wRef = Math.max(-p.W_MAX, Math.min(p.W_MAX, wRef));
    const dw = Math.max(-p.A_MAX * dt, Math.min(p.A_MAX * dt, wRef - this.w)); this.w += dw;
    if (this.searching) { v = p.V_SEARCH; this.searchAng += this.w * dt; }
    else v = p.V_BASE - (p.V_BASE - p.V_MIN) * Math.min(1, Math.abs(this.w) / p.W_MAX);
    const k = this.w * p.WHEEL_BASE / 2 / p.VMAX;
    let fL = v + k, fR = v - k;
    const hi = Math.max(fL, fR); if (hi > 1) { fL -= hi - 1; fR -= hi - 1; }
    fL = Math.max(-p.REV_MAX, fL); fR = Math.max(-p.REV_MAX, fR);
    const ramp = Math.min(1, (us - this.runStart) / (p.START_RAMP_MS * 1000));
    this.cmd = [this.toPwm(fL * ramp), this.toPwm(fR * ramp)];
    if (L.found && this.wideSide && Math.abs(this.lastPos - CENTER) < 1000) this.wideSide = 0;
    return this.cmd;
  }
}
