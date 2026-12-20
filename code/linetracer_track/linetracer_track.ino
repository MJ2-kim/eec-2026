// 라인트레이서 — 어려운 트랙용 (급커브 / 선 옆 가지 표시 / 가로 막대)
// NN 승압 H-브리지 드라이버, Arduino Pro Mini 5V 16MHz
// 시리얼 모니터 115200 baud, 줄 끝 "New Line". 명령 한 줄 입력 후 Enter
//
// 동작 요약
//   1) 센서 7개(A0 오른쪽 끝 ~ A6 왼쪽 끝)를 센서마다 따로 보정해서 0(흰색)~1(검정)로 맞춘다
//      반응 없는 센서는 보정 때 자동으로 빠진다 (off/on 명령으로 직접 빼고 넣을 수도 있다)
//   2) 검정으로 읽힌 센서를 이어진 덩어리로 묶고, 직전 선 위치에 가장 가까운 덩어리만 따라간다
//      → 선 옆 가지 표시나 다른 선이 잠깐 보여도 끌려가지 않는다
//   3) 덩어리가 넓으면(가지, 꺾이는 지점, 비스듬한 가로 막대) 선 위치를 그대로 유지하고, 넓어진 쪽을 "꺾일 방향"으로 기억한다
//   4) 검정이 아주 많으면(가로 막대) 잠깐 직진한다
//   5) 선을 놓치면 기억한 방향(없으면 마지막 선 위치 쪽)으로 제자리 회전해서 다시 찾는다 → 급커브 대응
//   6) 선이 가운데에서 멀어질수록 자동으로 감속한다
//
// 처음 순서 (바퀴를 띄우고)
//   x            정지 상태 확인
//   mt l / mt r  왼쪽/오른쪽 바퀴가 앞으로 도는지 확인 (거꾸로면 invl 1 / invr 1, 바뀌었으면 swap 1)
//   w            센서를 흰 바닥 위에 두고 흰색 측정
//   c            4초 동안 센서 줄을 검은 선 위로 좌우로 여러 번 쓸기 → 센서별 표 출력
//   v            값 계속 보기 (선 위치 e가 선이 오른쪽이면 +, 왼쪽이면 -로 나와야 정상)
//   save         저장 (보정값과 파라미터 모두)
//   g            주행 시작
//
// 명령
//   ?  파라미터 보기   g 주행   x 정지   v 값 계속 출력 켜기/끄기   p 센서 표
//   w  흰색 측정   c  쓸기 보정   u  내부 풀업 켜기/끄기(A0~A5, 바꾸면 w, c 다시)
//   off 3 / on 3   센서 A3 빼기/넣기
//   kp 30  kd 1.5   조향 게인 (e는 칸 단위, 선이 한 칸 벗어나면 kp만큼 좌우 PWM 차이)
//   sp 80   직선 기본 속도     minsp 40  커브 최저 속도     slow 0.5  감속 정도(0~1)
//   max 160 바퀴 최대 PWM      turn 90  선 놓쳤을 때 제자리 회전 PWM
//   minrun 30  모터가 서지 않는 최소 PWM
//   th 0.5  검정 판정 기준(정규화 값)    wide 3  이 개수 이상 이어지면 넓은 덩어리
//   cross 5 이 개수 이상 검정이면 가로 막대   crossms 120  가로 막대에서 직진하는 시간
//   hold 400  꺾일 방향을 기억하는 시간(ms)   lost 1500  선을 이만큼 못 찾으면 정지(ms)
//   invl 1 / invr 1 / swap 1   모터 방향 수정    dir -1  조향 방향 뒤집기
//   mt l / mt r   바퀴 하나만 1초 전진 시험
//   save / load / reset

#include <EEPROM.h>

const uint8_t NS = 7;
const uint8_t PIN_S[NS] = {A0, A1, A2, A3, A4, A5, A6};
const float POS[NS] = {3, 2, 1, 0, -1, -2, -3};   // + = 오른쪽

struct Params {
  uint16_t magic;
  float kp, kd;
  int sp, minsp, maxPwm, turn, minrun;
  float slow, th;
  int wide, crossN, crossMs, holdMs, lostMs;
  int invL, invR, swapLR;
  float steerDir;
  int pullup;
  uint8_t useMask;
  int whiteV[NS], blackV[NS];
  int calibrated;
};

const uint16_t MAGIC = 0x5452;   // 'TR'
Params C;

void setDefaults() {
  C.magic = MAGIC;
  C.kp = 30; C.kd = 1.5;
  C.sp = 80; C.minsp = 40; C.maxPwm = 160; C.turn = 90; C.minrun = 30;
  C.slow = 0.5; C.th = 0.5;
  C.wide = 3; C.crossN = 5; C.crossMs = 120; C.holdMs = 400; C.lostMs = 1500;
  C.invL = 0; C.invR = 0; C.swapLR = 0;
  C.steerDir = 1.0;
  C.pullup = 0;
  C.useMask = 0x7F;
  for (int i = 0; i < NS; i++) { C.whiteV[i] = 0; C.blackV[i] = 1023; }
  C.calibrated = 0;
}

// ---------- 상태 ----------
bool running = false, verbose = false;
float x[NS];
float e = 0, prevE = 0, dF = 0;
int turnSide = 1;                 // +1 오른쪽, -1 왼쪽
unsigned long turnSideUntil = 0;  // 이 시각까지는 기억한 꺾일 방향을 우선
unsigned long lostSince = 0, crossUntil = 0, lastLoop = 0, lastPrint = 0;
bool lost = false;
unsigned long virtSince = 0;     // 빠진 센서 밑에 선이 있다고 본 시작 시각
int lastDirL = -1, lastDirR = -1;
int outL = 0, outR = 0;
const char *mode = "stop";

char lineBuf[24];
uint8_t lineLen = 0;

void driveLR(int l, int r);

// ---------- 센서 ----------
int readRaw(int i) {
  analogRead(PIN_S[i]);
  return analogRead(PIN_S[i]);
}

bool used(int i) { return (C.useMask >> i) & 1; }

void applyPullup() {
  for (int i = 0; i < NS; i++) {
    if (PIN_S[i] == A6) continue;   // A6은 풀업 없음
    pinMode(PIN_S[i], C.pullup ? INPUT_PULLUP : INPUT);
  }
}

void readSensors() {
  for (int i = 0; i < NS; i++) {
    if (!used(i)) { x[i] = 0; continue; }
    float d = (float)(C.blackV[i] - C.whiteV[i]);
    if (fabs(d) < 1) d = 1;
    float v = (readRaw(i) - C.whiteV[i]) / d;   // 극성과 상관없이 흰색 0, 검정 1
    x[i] = constrain(v, 0.0, 1.0);
  }
}

void calWhite() {
  running = false; driveLR(0, 0);
  long acc[NS] = {0, 0, 0, 0, 0, 0, 0};
  for (int n = 0; n < 50; n++) { for (int i = 0; i < NS; i++) acc[i] += readRaw(i); delay(4); }
  for (int i = 0; i < NS; i++) { C.whiteV[i] = acc[i] / 50; C.blackV[i] = C.whiteV[i]; }
  C.calibrated = 0;
  Serial.println(F("흰색 측정 완료. 이제 c 로 선 위를 좌우로 쓸어 주세요"));
}

void printTable() {
  Serial.println(F("센서(왼쪽부터)  흰색  검정  차이  사용"));
  for (int i = NS - 1; i >= 0; i--) {
    Serial.print(F("  A")); Serial.print(i);
    Serial.print(F("(")); Serial.print(NS - i); Serial.print(F("번)   "));
    Serial.print(C.whiteV[i]); Serial.print(F("   "));
    Serial.print(C.blackV[i]); Serial.print(F("   "));
    Serial.print(C.blackV[i] - C.whiteV[i]); Serial.print(F("   "));
    if (used(i)) Serial.println(F("O")); else Serial.println(F("X(빠짐)"));
  }
}

void calSweep() {
  running = false; driveLR(0, 0);
  int mn[NS], mx[NS];
  for (int i = 0; i < NS; i++) { mn[i] = 1023; mx[i] = 0; }
  Serial.println(F("4초 동안 센서 줄을 검은 선 위로 좌우로 여러 번 지나가게 하세요"));
  unsigned long t0 = millis();
  while (millis() - t0 < 4000UL) {
    for (int i = 0; i < NS; i++) {
      int v = readRaw(i);
      if (v < mn[i]) mn[i] = v;
      if (v > mx[i]) mx[i] = v;
    }
  }
  int n = 0;
  for (int i = 0; i < NS; i++) {
    int up = mx[i] - C.whiteV[i], down = C.whiteV[i] - mn[i];
    C.blackV[i] = (up >= down) ? mx[i] : mn[i];
    bool ok = abs(C.blackV[i] - C.whiteV[i]) >= 80;
    if (ok) { C.useMask |= (1 << i); n++; } else C.useMask &= ~(1 << i);
  }
  C.calibrated = 1;
  printTable();
  if (n < 3) Serial.println(F("주의: 쓸 수 있는 센서가 3개 미만입니다"));
  else Serial.println(F("보정 완료. 마음에 들면 save"));
}

// ---------- 모터 ----------
void setMotor(uint8_t pwmPin, uint8_t dirPin, int &lastDir, int dirVal, int duty) {
  if (dirVal != lastDir) {
    analogWrite(pwmPin, 0);          // 방향을 바꿀 때는 PWM을 먼저 끈다
    delayMicroseconds(200);
    digitalWrite(dirPin, dirVal);
    lastDir = dirVal;
  }
  analogWrite(pwmPin, duty);
}

int applyMinRun(int v) {
  int a = abs(v);
  if (a < C.minrun / 2) return 0;
  if (a < C.minrun) return v > 0 ? C.minrun : -C.minrun;
  return v;
}

// 값: -255~255, + = 전진. 기본: 왼쪽 DIR 8 LOW = 전진, 오른쪽 DIR 9 HIGH = 전진
void driveLR(int l, int r) {
  l = constrain(l, -C.maxPwm, C.maxPwm);
  r = constrain(r, -C.maxPwm, C.maxPwm);
  l = applyMinRun(l);
  r = applyMinRun(r);
  outL = l; outR = r;
  if (C.swapLR) { int t = l; l = r; r = t; }
  int fwdL = C.invL ? HIGH : LOW;
  int fwdR = C.invR ? LOW : HIGH;
  if (l < 0) setMotor(5, 8, lastDirL, !fwdL, -l); else setMotor(5, 8, lastDirL, fwdL, l);
  if (r < 0) setMotor(6, 9, lastDirR, !fwdR, -r); else setMotor(6, 9, lastDirR, fwdR, r);
}

// ---------- 선 찾기 ----------
// 결과: 0 = 선 없음, 1 = 선 있음(e 갱신), 2 = 가로 막대
int findLine(float &pos) {
  bool b[NS];
  int nBlack = 0, nUsed = 0;
  for (int i = 0; i < NS; i++) {
    b[i] = used(i) && x[i] >= C.th;
    if (used(i)) nUsed++;
    if (b[i]) nBlack++;
  }
  if (nBlack == 0) {
    float s = 0;                      // 기준 미만이라도 약하게 보이면 그쪽으로
    for (int i = 0; i < NS; i++) s += x[i];
    if (s < 0.25) {
      // 빠진(죽은) 센서 바로 밑에 선이 있으면 양옆 센서에도 안 보인다.
      // 직전 선 위치가 안쪽의 빠진 센서 근처였다면 잠깐(최대 300 ms) 그 아래에 선이 있다고 본다
      unsigned long ms = millis();
      for (int k = 1; k < NS - 1; k++) {
        if (!used(k) && used(k - 1) && used(k + 1) && fabs(POS[k] - e) <= 0.8) {
          if (virtSince == 0) virtSince = ms;
          if (ms - virtSince < 300) { pos = POS[k]; return 1; }
        }
      }
      return 0;
    }
  }
  virtSince = 0;
  // 가로 막대: 검정이 많고, 쓰는 센서 중 맨 오른쪽과 맨 왼쪽이 둘 다 검정일 때만
  // (급커브 꼭짓점은 한쪽으로만 넓게 보이므로 가로 막대로 보지 않는다)
  int rightMost = -1, leftMost = -1;
  for (int k = 0; k < NS; k++) if (used(k)) { if (rightMost < 0) rightMost = k; leftMost = k; }
  // 가운데(A3)도 검정이고, 빠진 센서를 빼면 검정이 아닌 센서가 1개 이하일 때만 가로 막대
  if (nBlack >= C.crossN && rightMost >= 0 && b[rightMost] && b[leftMost]
      && (!used(3) || b[3]) && nBlack >= nUsed - 1) return 2;

  // 이어진 덩어리 찾기 (빠진 센서는 건너뛰고 이어진 것으로 본다)
  float bestDist = 99, bestPos = 0, bestLo = 0, bestHi = 0;
  int bestW = 0;
  bool found = false;
  int i = 0;
  while (i < NS) {
    if (!b[i]) { i++; continue; }
    float sw = 0, s = 0, lo = POS[i], hi = POS[i];
    int w = 0, j = i;
    while (j < NS && (b[j] || (!used(j) && j + 1 < NS && b[j + 1]))) {
      if (b[j]) { sw += POS[j] * x[j]; s += x[j]; w++; if (POS[j] < lo) lo = POS[j]; if (POS[j] > hi) hi = POS[j]; }
      j++;
    }
    float c = (s > 0) ? sw / s : POS[i];
    float dist = fabs(c - e);
    if (!found || dist < bestDist) {
      found = true; bestDist = dist; bestPos = c; bestW = w; bestLo = lo; bestHi = hi;
    }
    i = j;
  }
  if (!found) {   // 약한 신호만 있을 때: 전체 가중 평균
    float sw = 0, s = 0;
    for (int k = 0; k < NS; k++) { sw += POS[k] * x[k]; s += x[k]; }
    pos = sw / s;
    return 1;
  }

  if (bestW >= C.wide) {
    // 넓은 덩어리: 선 옆 가지, 꺾이는 지점, 비스듬한 가로 막대
    // 직전 선 위치가 덩어리 안에 있으면 그 위치를 그대로 유지하고(끌려가지 않음),
    // 밖에 있으면 가까운 가장자리를 따라간다
    if (e >= bestLo - 0.5 && e <= bestHi + 0.5) pos = e;
    else if (fabs(bestLo - e) <= fabs(bestHi - e)) pos = bestLo + 0.5;
    else pos = bestHi - 0.5;
    // 더 많이 넓어진 쪽을 꺾일 방향으로 기억 (차이가 뚜렷할 때만)
    float extR = bestHi - e, extL = e - bestLo;
    if (extR - extL >= 1.5) { turnSide = 1; turnSideUntil = millis() + C.holdMs; }
    else if (extL - extR >= 1.5) { turnSide = -1; turnSideUntil = millis() + C.holdMs; }
    return 1;
  }
  pos = bestPos;
  return 1;
}

// ---------- 시리얼 ----------
void printParams() {
  Serial.print(F("kp ")); Serial.print(C.kp, 2);
  Serial.print(F("  kd ")); Serial.print(C.kd, 2);
  Serial.print(F("  sp ")); Serial.print(C.sp);
  Serial.print(F("  minsp ")); Serial.print(C.minsp);
  Serial.print(F("  slow ")); Serial.print(C.slow, 2);
  Serial.print(F("  max ")); Serial.print(C.maxPwm);
  Serial.print(F("  turn ")); Serial.print(C.turn);
  Serial.print(F("  minrun ")); Serial.println(C.minrun);
  Serial.print(F("th ")); Serial.print(C.th, 2);
  Serial.print(F("  wide ")); Serial.print(C.wide);
  Serial.print(F("  cross ")); Serial.print(C.crossN);
  Serial.print(F("  crossms ")); Serial.print(C.crossMs);
  Serial.print(F("  hold ")); Serial.print(C.holdMs);
  Serial.print(F("  lost ")); Serial.print(C.lostMs);
  Serial.print(F("  invl ")); Serial.print(C.invL);
  Serial.print(F("  invr ")); Serial.print(C.invR);
  Serial.print(F("  swap ")); Serial.print(C.swapLR);
  Serial.print(F("  dir ")); Serial.print(C.steerDir, 0);
  Serial.print(F("  pullup ")); Serial.print(C.pullup);
  Serial.print(F("  보정 ")); Serial.print(C.calibrated);
  Serial.println(running ? F("  [주행중]") : F("  [정지]"));
}

void printValues() {
  Serial.print(F("x(왼→오) "));
  for (int i = NS - 1; i >= 0; i--) {
    if (used(i)) Serial.print(x[i], 1); else Serial.print(F("-"));
    Serial.print(' ');
  }
  Serial.print(F(" e ")); Serial.print(e, 2);
  Serial.print(F("  L/R ")); Serial.print(outL); Serial.print('/'); Serial.print(outR);
  Serial.print(F("  ")); Serial.println(mode);
}

void handleLine(char *s) {
  while (*s == ' ') s++;
  if (*s == 0) return;
  char *val = s;
  while (*val && *val != ' ') val++;
  bool hasVal = false;
  if (*val == ' ') { *val = 0; val++; while (*val == ' ') val++; hasVal = (*val != 0); }
  float v = hasVal ? atof(val) : 0;

  if (s[1] == 0) {
    char c = s[0];
    if (c == '?') { printParams(); return; }
    if (c == 'g') {
      if (!C.calibrated) { Serial.println(F("먼저 w, c 로 보정하세요")); return; }
      running = true; lost = false; e = 0; prevE = 0; dF = 0; turnSideUntil = 0;
      Serial.println(F("주행 시작")); return;
    }
    if (c == 'x') { running = false; driveLR(0, 0); mode = "stop"; Serial.println(F("정지")); return; }
    if (c == 'v') { verbose = !verbose; return; }
    if (c == 'p') { printTable(); return; }
    if (c == 'w') { calWhite(); return; }
    if (c == 'c') { calSweep(); return; }
    if (c == 'u') {
      C.pullup = !C.pullup; applyPullup(); C.calibrated = 0;
      Serial.println(C.pullup ? F("풀업 켬. w, c 다시") : F("풀업 끔. w, c 다시"));
      return;
    }
  }
  if (strcmp(s, "mt") == 0) {
    if (running) { Serial.println(F("먼저 x 로 정지하세요")); return; }
    bool left = (val[0] == 'l' || val[0] == 'L');
    Serial.println(left ? F("왼쪽 바퀴 1초 전진") : F("오른쪽 바퀴 1초 전진"));
    if (left) driveLR(C.sp, 0); else driveLR(0, C.sp);
    delay(1000); driveLR(0, 0); Serial.println(F("끝"));
    return;
  }
  if (strcmp(s, "save") == 0) { EEPROM.put(0, C); Serial.println(F("저장함")); return; }
  if (strcmp(s, "load") == 0) {
    Params t; EEPROM.get(0, t);
    if (t.magic == MAGIC) { C = t; applyPullup(); Serial.println(F("불러옴")); } else Serial.println(F("저장값 없음"));
    printParams(); return;
  }
  if (strcmp(s, "reset") == 0) { setDefaults(); applyPullup(); Serial.println(F("기본값 (보정도 다시 하세요)")); printParams(); return; }
  if (!hasVal) { Serial.print(F("값이 없음: ")); Serial.println(s); return; }

  if      (strcmp(s, "kp") == 0)      C.kp = v;
  else if (strcmp(s, "kd") == 0)      C.kd = v;
  else if (strcmp(s, "sp") == 0)      C.sp = constrain((int)v, 0, 255);
  else if (strcmp(s, "minsp") == 0)   C.minsp = constrain((int)v, 0, 255);
  else if (strcmp(s, "slow") == 0)    C.slow = constrain(v, 0.0, 1.0);
  else if (strcmp(s, "max") == 0)     C.maxPwm = constrain((int)v, 0, 255);
  else if (strcmp(s, "turn") == 0)    C.turn = constrain((int)v, 0, 255);
  else if (strcmp(s, "minrun") == 0)  C.minrun = constrain((int)v, 0, 255);
  else if (strcmp(s, "th") == 0)      C.th = constrain(v, 0.05, 0.95);
  else if (strcmp(s, "wide") == 0)    C.wide = constrain((int)v, 2, 7);
  else if (strcmp(s, "cross") == 0)   C.crossN = constrain((int)v, 3, 7);
  else if (strcmp(s, "crossms") == 0) C.crossMs = constrain((int)v, 0, 2000);
  else if (strcmp(s, "hold") == 0)    C.holdMs = constrain((int)v, 0, 3000);
  else if (strcmp(s, "lost") == 0)    C.lostMs = constrain((int)v, 100, 10000);
  else if (strcmp(s, "invl") == 0)    C.invL = (v != 0);
  else if (strcmp(s, "invr") == 0)    C.invR = (v != 0);
  else if (strcmp(s, "swap") == 0)    C.swapLR = (v != 0);
  else if (strcmp(s, "dir") == 0)     C.steerDir = (v < 0) ? -1.0 : 1.0;
  else if (strcmp(s, "off") == 0)     { int k = (int)v; if (k >= 0 && k < NS) C.useMask &= ~(1 << k); printTable(); return; }
  else if (strcmp(s, "on") == 0)      { int k = (int)v; if (k >= 0 && k < NS) C.useMask |= (1 << k); printTable(); return; }
  else { Serial.print(F("모르는 명령: ")); Serial.println(s); return; }
  printParams();
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) { lineBuf[lineLen] = 0; handleLine(lineBuf); lineLen = 0; }
    } else if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
  }
}

// ---------- 메인 ----------
void setup() {
  pinMode(5, OUTPUT); pinMode(6, OUTPUT); pinMode(8, OUTPUT); pinMode(9, OUTPUT);
  analogWrite(5, 0); analogWrite(6, 0);
  Serial.begin(115200);
  delay(100);
  setDefaults();
  Params t; EEPROM.get(0, t);
  if (t.magic == MAGIC) { C = t; Serial.println(F("저장값 사용")); } else Serial.println(F("기본값 사용 (w, c 로 보정하세요)"));
  applyPullup();
  driveLR(0, 0);
  Serial.println(F("어려운 트랙용 라인트레이서. ? 파라미터, w/c 보정, v 값, g 주행, x 정지"));
  printParams();
}

void loop() {
  readSerial();
  unsigned long now = micros();
  if (now - lastLoop < 2000UL) return;     // 2 ms 주기
  float dt = (now - lastLoop) / 1000000.0;
  if (dt > 0.05) dt = 0.05;
  lastLoop = now;

  readSensors();
  if (verbose && millis() - lastPrint > 100) { lastPrint = millis(); printValues(); }
  if (!running) return;

  unsigned long ms = millis();
  float pos;
  int r = findLine(pos);

  if (r == 2) {                       // 가로 막대: 잠깐 직진
    crossUntil = ms + C.crossMs;
    lost = false;
  }
  if (ms < crossUntil) {
    mode = "cross";
    driveLR(C.minsp, C.minsp);
    return;
  }

  if (r == 0) {                       // 선을 놓침: 꺾일 방향으로 제자리 회전
    if (!lost) { lost = true; lostSince = ms; }
    if (ms - lostSince > (unsigned long)C.lostMs) {
      running = false; driveLR(0, 0); mode = "stop";
      Serial.println(F("선을 찾지 못해 정지"));
      return;
    }
    int side = (ms < turnSideUntil) ? turnSide : (e >= 0 ? 1 : -1);
    side *= (int)C.steerDir;
    mode = "search";
    driveLR(side * C.turn, -side * C.turn);
    return;
  }

  // 선 있음: PD 조향 + 자동 감속
  if (lost) { prevE = pos; dF = 0; lost = false; }
  e = pos;
  float dE = (e - prevE) / dt;
  dF = 0.8 * dF + 0.2 * dE;
  prevE = e;
  float steer = C.steerDir * (C.kp * e + C.kd * dF);
  float k = 1.0 - C.slow * fabs(e) / 3.0;
  if (k < 0) k = 0;
  int base = C.minsp + (int)((C.sp - C.minsp) * k);
  int l = base + (int)steer;          // 선이 오른쪽(e > 0)이면 왼쪽 바퀴가 빨라져 오른쪽으로 돈다
  int rr = base - (int)steer;
  mode = "line";
  driveLR(l, rr);
}
