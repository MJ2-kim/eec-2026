// main8: 처음부터 새로 짠 연속 제어 버전 (각속도 명령 + 연속 속도)
//   선 위치 오차 -> 원하는 각속도 -> 각가속도 제한 -> 두 바퀴 속도. 곡선이 급할수록 속도를 연속으로 줄임
//   값은 시뮬레이터 최적화 결과 (sim/main6_fit_2026-12-21, main8_params.json)
//   시간은 전부 실제 시간 (Timer0을 8배로 바꾼 만큼 nowUs()에서 보정)

const uint8_t TRACK = 1;   // 1 = 마커 트랙(← 출발), 2 = 교차로 트랙(→ 출발)

// 핀
const uint8_t SENSOR_PINS[7] = {A6, A5, A4, A3, A2, A1, A0};
const uint8_t L_PWM = 6, L_DIR = 9, R_PWM = 5, R_DIR = 8;
const uint8_t DIR_FWD = LOW;
const uint8_t LED_PIN = 13;

// 센서 보정값 (A6..A0, min = 검정, max = 흰색)
const uint16_t CAL_MIN[7] = {32, 205, 222, 269, 242, 241, 183};
const uint16_t CAL_MAX[7] = {105, 302, 317, 320, 318, 317, 305};

// 주행 (속도는 최대 속도 대비 0~1, 각속도는 rad/s)
const float V_BASE  = 0.90;   // 직선 속도
const float V_MIN   = 0.42;   // 가장 급한 곡선 속도
const float W_MAX   = 8.3;    // 각속도 최대
const float KW      = 16.2;   // 오차 -> 각속도
const float KWD     = 0.057;  // 오차 변화율 -> 각속도
const uint8_t D_SPAN_MS = 20; // 오차 변화율 계산 간격
const float A_MAX   = 320;    // 각가속도 제한 (rad/s^2)
const float DEAD_E  = 0.12;   // 이 안쪽 오차는 직진
const float REV_MAX = 0.65;   // 안쪽 바퀴 역회전 최대

// 선을 놓쳤을 때
const uint16_t LOST_HOLD_MS = 8;   // 이만큼은 그대로 진행
const float V_SEARCH = 0.22, W_SEARCH = 11.0;
const float SEARCH_ANG = 2.4;      // 이만큼(rad, 약 137도) 돌아도 못 찾으면 정지 (역주행 방지)
const uint16_t SEARCH_MS = 1500;

// 교차로 (TRACK 2)
const uint8_t CROSS_W = 5;
const uint16_t CROSS_HOLD_MS = 120;

// 판정, 모터
const int DARK_TH = 500, FAINT_TH = 300;
const int DB = 30;                  // 바퀴가 도는 최소 PWM
const uint16_t START_RAMP_MS = 400;
const uint16_t AUTO_DELAY_MS = 1500; // 선 위에 두면 이만큼 뒤 출발
const float WHEEL_BASE = 106, VMAX = 534;   // mm, mm/s

const int CENTER = 3000;

// ---------------------------------------------------------------------
// 시간: Timer0 분주비 8이라 micros()가 8배 빠름 -> 차이만 쌓아서 실제 us로
unsigned long nowUs() {
  static unsigned long lastRaw = 0, acc = 0, rem = 0;
  unsigned long raw = micros();
  rem += raw - lastRaw; lastRaw = raw;
  acc += rem >> 3; rem &= 7;
  return acc;
}
void waitMs(unsigned long ms) { unsigned long t0 = nowUs(); while (nowUs() - t0 < ms * 1000UL) {} }

// ---------------------------------------------------------------------
// 모터
int8_t lDir = -1, rDir = -1;
void driveOne(uint8_t pwmPin, uint8_t dirPin, int pwm, int8_t &dirState) {
  int8_t d = pwm >= 0 ? 1 : 0;
  if (d != dirState) {
    analogWrite(pwmPin, 0);
    delayMicroseconds(100);
    digitalWrite(dirPin, d ? DIR_FWD : !DIR_FWD);
    dirState = d;
  }
  analogWrite(pwmPin, constrain(abs(pwm), 0, 255));
}
int toPwm(float f) {
  float a = fabs(f);
  if (a < 0.005) return 0;
  int v = (int)(DB + a * (255 - DB) + 0.5);
  if (v > 255) v = 255;
  return f < 0 ? -v : v;
}
void setMotors(int l, int r) { driveOne(L_PWM, L_DIR, l, lDir); driveOne(R_PWM, R_DIR, r, rDir); }

// ---------------------------------------------------------------------
// 센서
int sv[7];
void readSensors() {
  for (uint8_t i = 0; i < 7; i++) {
    int raw = analogRead(SENSOR_PINS[i]);
    int range = (int)CAL_MAX[i] - (int)CAL_MIN[i];
    long v = range > 0 ? (long)(raw - (int)CAL_MIN[i]) * 1000 / range : 0;
    sv[i] = 1000 - (int)constrain(v, 0, 1000);
  }
}

int lastPos = CENTER;
int8_t wideSide = 0;
unsigned long crossUntil = 0;
bool crossOn = false;

int wpos(int8_t a, int8_t b) {
  if (a < 0) a = 0;
  if (b > 6) b = 6;
  long w = 0, s = 0;
  for (int8_t i = a; i <= b; i++) if (sv[i] > 50) { w += (long)sv[i] * i * 1000; s += sv[i]; }
  return s ? (int)(w / s) : lastPos;
}

// 선 찾기. found = 선이 보임, pos = 위치, cross = 교차로 위
bool lineFound; int linePos; bool lineCross;
void findLine(unsigned long us) {
  int8_t ref = (lastPos + 500) / 1000, bA = -1, bB = -1, bD = 127, i = 0;
  while (i < 7) {
    if (sv[i] > DARK_TH) {
      int8_t a = i;
      while (i < 7 && sv[i] > DARK_TH) i++;
      int8_t b = i - 1, d = ref < a ? a - ref : ref > b ? ref - b : 0;
      if (d < bD) { bD = d; bA = a; bB = b; }
    } else i++;
  }
  lineCross = false;
  if (bA < 0) {
    int8_t m = 0;
    for (int8_t j = 1; j < 7; j++) if (sv[j] > sv[m]) m = j;
    lineFound = sv[m] > FAINT_TH;
    linePos = lineFound ? wpos(m - 1, m + 1) : lastPos;
    return;
  }
  lineFound = true;
  int8_t width = bB - bA + 1;
  if (width >= CROSS_W) {
    if (TRACK == 2) { crossUntil = us + CROSS_HOLD_MS * 1000UL; crossOn = true; lineCross = true; linePos = lastPos; }
    else linePos = wpos(bA - 1, bB + 1);
    return;
  }
  if (width <= 2) { linePos = wpos(bA - 1, bB + 1); return; }
  int8_t le = ref - bA, ri = bB - ref;
  if (ri > le)      { wideSide = 1;  linePos = wpos(bA - 1, bA + 1); }
  else if (le > ri) { wideSide = -1; linePos = wpos(bB - 1, bB + 1); }
  else linePos = wpos(bA - 1, bB + 1);
}

// ---------------------------------------------------------------------
// 주행 상태
float w = 0;                       // 지금 각속도 명령
float eHist[D_SPAN_MS + 1];
uint8_t eIdx = 0, eCount = 0;
int8_t lastSide = 1, lostSide = 1, searchDir = 1;
bool lostOn = false, searching = false;
unsigned long lostSince = 0, searchStart = 0, runStart = 0;
float searchAng = 0;

bool started = false;
unsigned long lineSince = 0, otherSince = 0, lastBlink = 0;
bool blinkOn = false;

void resetRun() {
  lastPos = CENTER; wideSide = 0; crossOn = false; w = 0; eIdx = 0; eCount = 0;
  lastSide = 1; lostOn = false; searching = false; searchAng = 0;
}

// 대기 중: 붙은 검정 1~3개가 AUTO_DELAY_MS 동안 보이면 출발
bool isLine() {
  uint8_t dark = 0; int8_t first = -1, last = -1;
  for (uint8_t i = 0; i < 7; i++) if (sv[i] > DARK_TH) { dark++; if (first < 0) first = i; last = i; }
  return dark >= 1 && dark <= 3 && (uint8_t)(last - first + 1) == dark;
}

void setup() {
  TCCR0B = (TCCR0B & 0xF8) | 0x02;   // 5·6번 핀 PWM 약 7.8 kHz
  ADCSRA = (ADCSRA & 0xF8) | 0x04;   // analogRead 빠르게
  pinMode(L_PWM, OUTPUT); pinMode(L_DIR, OUTPUT);
  pinMode(R_PWM, OUTPUT); pinMode(R_DIR, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  setMotors(0, 0);
}

void loop() {
  static unsigned long lastLoop = 0;
  unsigned long us = nowUs();
  if (us - lastLoop < 1000) return;
  float dt = (us - lastLoop) / 1e6;
  if (dt > 0.01) dt = 0.001;
  lastLoop = us;
  readSensors();

  if (!started) {
    setMotors(0, 0);
    if (us - lastBlink >= (lineSince ? 100000UL : 500000UL)) { lastBlink = us; blinkOn = !blinkOn; digitalWrite(LED_PIN, blinkOn); }
    if (isLine()) {
      otherSince = 0;
      if (!lineSince) lineSince = us;
      if (us - lineSince >= AUTO_DELAY_MS * 1000UL) { resetRun(); started = true; runStart = us; lineSince = 0; digitalWrite(LED_PIN, LOW); }
    } else {
      if (!otherSince) otherSince = us;
      if (us - otherSince > 300000UL) lineSince = 0;
    }
    return;
  }

  findLine(us);
  float wRef;
  if (lineFound) {
    lostOn = false;
    searching = false;
    digitalWrite(LED_PIN, LOW);
    if (!lineCross) lastPos = linePos;
    float e = (lineCross || (crossOn && (long)(crossUntil - us) > 0)) ? 0 : (lastPos - CENTER) / 3000.0;
    if (fabs(e) > 0.15) lastSide = e > 0 ? 1 : -1;
    eHist[eIdx] = e; eIdx = (eIdx + 1) % (D_SPAN_MS + 1);
    if (eCount < D_SPAN_MS + 1) eCount++;
    float old = eCount > D_SPAN_MS ? eHist[eIdx] : eHist[0];
    uint8_t span = eCount > D_SPAN_MS ? D_SPAN_MS : eCount - 1;
    float de = span ? (e - old) / (span * 0.001) : 0;
    float eP = fabs(e) <= DEAD_E ? 0 : e - (e > 0 ? DEAD_E : -DEAD_E);
    wRef = KW * eP + KWD * de;
  } else {
    if (!lostOn) { lostOn = true; lostSince = us; lostSide = wideSide ? wideSide : lastSide; }
    if (!searching && us - lostSince < LOST_HOLD_MS * 1000UL) wRef = w;
    else {
      if (!searching) { searching = true; searchDir = lostSide; searchAng = 0; searchStart = us; }
      digitalWrite(LED_PIN, HIGH);
      if (fabs(searchAng) > SEARCH_ANG || us - searchStart > SEARCH_MS * 1000UL) {
        setMotors(0, 0); started = false; lineSince = 0; return;
      }
      wRef = searchDir * W_SEARCH;
    }
  }

  wRef = constrain(wRef, -W_MAX, W_MAX);
  float dw = constrain(wRef - w, -A_MAX * dt, A_MAX * dt);
  w += dw;

  float v;
  if (searching) { v = V_SEARCH; searchAng += w * dt; }
  else v = V_BASE - (V_BASE - V_MIN) * min(1.0, fabs(w) / W_MAX);

  float k = w * WHEEL_BASE / 2 / VMAX;
  float fL = v + k, fR = v - k;
  float hi = max(fL, fR);
  if (hi > 1) { fL -= hi - 1; fR -= hi - 1; }
  if (fL < -REV_MAX) fL = -REV_MAX;
  if (fR < -REV_MAX) fR = -REV_MAX;

  float ramp = (us - runStart) / (START_RAMP_MS * 1000.0);
  if (ramp > 1) ramp = 1;
  setMotors(toPwm(fL * ramp), toPwm(fR * ramp));

  if (lineFound && wideSide && abs(lastPos - CENTER) < 1000) wideSide = 0;
}
