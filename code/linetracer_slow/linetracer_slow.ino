// 라인트레이서 — 가장 느리게 + 선 따라가기 최적화 / NN 승압 H-브리지 드라이버용
// 시리얼 모니터 115200 baud, 입력칸에 글자를 쓰고 Enter
//
// 특징
//   - 센서 A0~A6 일곱 개를 모두 읽고, 보정 때 반응이 없는 센서(죽은 센서)는 자동으로 제외한다
//     (납땜을 고쳐서 살아난 센서는 보정만 다시 하면 자동으로 들어온다)
//   - 흰색 기준값과 좌우로 쓸어서 잰 값으로 센서마다 정규화 → 극성(흰색이 높은지 낮은지)이 달라도 동작한다
//   - 속도는 모터가 멈추지 않는 최소 PWM(minRun) 바로 위까지 낮춘다
//   - 내부 풀업은 기본 끔(예시 코드와 같음). 사용 센서가 적게 잡히면 u 로 켜고 w, c 를 다시 한다
//     (A6은 내부 풀업이 없어서 u 와 상관없이 항상 풀업 없음)
//   - 선 위치는 센서 가중 평균, 조향은 PD 제어, 선을 놓치면 마지막에 있던 쪽으로 천천히 회전한다
//   - 역회전도 |PWM| 그대로 (우리 드라이버: DIR이 방향, PWM HIGH가 구동)
//
// 사용 순서 (바퀴를 바닥에서 띄우고 먼저 시험)
//   1) 센서를 흰 바닥 위에 두고  w   (흰색 기준 측정)
//   2) c 를 누르고 4초 동안 센서 줄을 검은 선 위로 좌우로 여러 번 지나가게 한다
//      → 표에서 살아 있는 센서가 "사용"으로 나온다
//   3) v 로 값을 켜서 흰색에서 0, 검은 선에서 1 쪽으로 나오는지 확인
//   4) g 로 출발, x 로 정지
//
// 키
//   g 주행 시작   x 또는 스페이스 정지   u 내부 풀업 켜기/끄기 (바꾸면 w, c 다시)
//   w 흰색 기준 측정   c 쓸어서 보정(4초)   p 표 출력   v 값 계속 출력 켜기/끄기
//   + / - 기본 속도 ±5 (minRun보다 낮아지지 않음)   m / M 최소 구동 PWM ±5 (모터가 멈춰 서면 올린다)
//   < / > 바퀴 최대 PWM -5 / +5
//   k / K Kp -2 / +2   d / D Kd -0.01 / +0.01   [ / ] 왼쪽 모터 보정 -5 / +5

const uint8_t PWM_L = 5, DIR_L = 8;
const uint8_t PWM_R = 6, DIR_R = 9;
const bool DIR_FWD = 0;                  // 반대로 돌면 1로 바꾼다

const uint8_t NS = 7;
const uint8_t PIN_S[NS] = {A0, A1, A2, A3, A4, A5, A6};   // 오른쪽 → 왼쪽 (예시 코드와 같음)
const float POS_S[NS] = {3.0, 2.0, 1.0, 0.0, -1.0, -2.0, -3.0};  // 가운데(A3) 기준 칸. + = 오른쪽

const int MIN_SPAN = 120;                // 흰색과 가장 먼 값의 차이가 이보다 작으면 죽은 센서로 본다
const float LOST_TH = 0.12;              // 살아 있는 센서 합이 이보다 작으면 선을 놓친 것 (죽은 센서 바로 밑에 선이 있어도 양옆 센서로 잡히게 낮게)
const unsigned long LOST_STOP_MS = 2000; // 이 시간 동안 못 찾으면 정지
const unsigned long LOOP_US = 5000;      // 제어 주기 5 ms
const int DEAD_PWM = 10;                 // 이보다 작은 출력은 0으로 (떨림 방지)

int baseSpeed = 35;                      // 기본 속도
int minRun = 25;                         // 바퀴가 실제로 도는 최소 PWM (모터가 멈추면 M 으로 올림)
int maxOut = 70;                         // 한 바퀴의 최대 PWM (커브에서 바깥 바퀴가 너무 빨라지지 않게, < > 로 조절)
float Kp = 22.0;                         // 선이 한 칸 벗어날 때 좌우 바퀴 차이
float Kd = 0.03;
int trimL = 0;
bool pullup = false;                     // 내부 풀업 (A0~A5만 가능)

int whiteV[NS], farV[NS];
bool alive[NS];
bool haveWhite = false, haveSweep = false;

bool running = false, verbose = false, lost = false;
float lastE = 0, prevE = 0, dFilt = 0;
unsigned long lostSince = 0, lastLoop = 0, lastPrint = 0;
bool lastDirL = DIR_FWD, lastDirR = DIR_FWD;
int outL = 0, outR = 0;

// minRun보다 약하면 모터가 그냥 서 있으므로: 절반 미만은 0(완전히 멈춤), 그 이상은 minRun으로 올린다
// → 안쪽 바퀴가 멈출 수 있어서 급커브도 돈다
int applyMin(int v) {
  int a = abs(v);
  if (a < DEAD_PWM || a < minRun / 2) return 0;
  if (a < minRun) return (v > 0) ? minRun : -minRun;
  return v;
}

void setPullup() {
  for (int i = 0; i < NS; i++) {
    if (PIN_S[i] == A6) continue;          // A6은 아날로그 전용이라 풀업이 없다
    pinMode(PIN_S[i], pullup ? INPUT_PULLUP : INPUT);
  }
}

void driveOne(uint8_t pwmPin, uint8_t dirPin, int value, bool &lastDir) {
  value = constrain(value, -255, 255);
  bool dir = (value >= 0) ? DIR_FWD : !DIR_FWD;
  if (dir != lastDir) {
    analogWrite(pwmPin, 0);   // 방향을 바꿀 때는 PWM을 먼저 끄고 잠깐 기다린다
    delay(5);
    digitalWrite(dirPin, dir);
    lastDir = dir;
  }
  analogWrite(pwmPin, abs(value));
}

void drive(int l, int r) {
  l = applyMin(l);
  r = applyMin(r);
  outL = l;
  outR = r;
  driveOne(PWM_L, DIR_L, l, lastDirL);
  driveOne(PWM_R, DIR_R, r, lastDirR);
}

void stopMotors() {
  outL = 0;
  outR = 0;
  driveOne(PWM_L, DIR_L, 0, lastDirL);
  driveOne(PWM_R, DIR_R, 0, lastDirR);
}

int readRaw(int i) {
  analogRead(PIN_S[i]);        // 채널 전환 직후 첫 값은 버린다
  return analogRead(PIN_S[i]);
}

// 흰색 0, 선(흰색에서 가장 멀어지는 쪽) 1
float normalize(int i, int raw) {
  if (!alive[i]) return 0.0;
  float d = (float)(farV[i] - whiteV[i]);
  float x = (raw - whiteV[i]) / d;
  if (x < 0.0) x = 0.0;
  if (x > 1.0) x = 1.0;
  return x;
}

void printTable() {
  Serial.println(F("센서  핀  흰색  끝값  차이  상태"));
  for (int i = 0; i < NS; i++) {
    Serial.print(F(" "));
    Serial.print(i);
    Serial.print(F("    A"));
    Serial.print(i);
    Serial.print(F("  "));
    Serial.print(whiteV[i]);
    Serial.print(F("   "));
    Serial.print(farV[i]);
    Serial.print(F("   "));
    Serial.print(farV[i] - whiteV[i]);
    Serial.print(F("   "));
    Serial.println(alive[i] ? F("사용") : F("제외(반응 없음)"));
  }
}

void calWhite() {
  running = false;
  stopMotors();
  long acc[NS];
  for (int i = 0; i < NS; i++) acc[i] = 0;
  const int N = 50;
  for (int n = 0; n < N; n++) {
    for (int i = 0; i < NS; i++) acc[i] += readRaw(i);
    delay(5);
  }
  for (int i = 0; i < NS; i++) {
    whiteV[i] = (int)(acc[i] / N);
    farV[i] = whiteV[i];
    alive[i] = false;
  }
  haveWhite = true;
  haveSweep = false;
  Serial.println(F("흰색 기준 측정 완료. 이제 c 를 누르고 센서를 선 위로 좌우로 쓸어 주세요"));
}

void calSweep() {
  if (!haveWhite) {
    Serial.println(F("먼저 w 로 흰색 기준을 측정하세요"));
    return;
  }
  running = false;
  stopMotors();
  int mn[NS], mx[NS];
  for (int i = 0; i < NS; i++) { mn[i] = 1023; mx[i] = 0; }
  Serial.println(F("4초 동안 센서 줄을 흰 바닥과 검은 선 위로 좌우로 여러 번 지나가게 하세요"));
  unsigned long t0 = millis();
  while (millis() - t0 < 4000UL) {
    for (int i = 0; i < NS; i++) {
      int v = readRaw(i);
      if (v < mn[i]) mn[i] = v;
      if (v > mx[i]) mx[i] = v;
    }
    delay(2);
  }
  int count = 0;
  for (int i = 0; i < NS; i++) {
    int up = mx[i] - whiteV[i];
    int down = whiteV[i] - mn[i];
    farV[i] = (up >= down) ? mx[i] : mn[i];
    alive[i] = (abs(farV[i] - whiteV[i]) >= MIN_SPAN);
    if (alive[i]) count++;
  }
  haveSweep = true;
  printTable();
  if (count < 2) Serial.println(F("주의: 쓸 수 있는 센서가 2개 미만이다. 다시 c 로 보정하거나 센서를 확인하세요"));
}

void printValues() {
  Serial.print(F("raw "));
  for (int i = 0; i < NS; i++) {
    Serial.print(readRaw(i));
    Serial.print(' ');
  }
  Serial.print(F(" x "));
  for (int i = 0; i < NS; i++) {
    Serial.print(normalize(i, readRaw(i)), 2);
    Serial.print(' ');
  }
  Serial.print(F(" 출력 L/R "));
  Serial.print(outL);
  Serial.print('/');
  Serial.print(outR);
  Serial.println(running ? F("  주행중") : F("  정지"));
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'g':
        if (!haveSweep) { Serial.println(F("먼저 w, c 보정을 하세요")); break; }
        running = true; lost = false; prevE = 0; dFilt = 0;
        Serial.println(F("주행 시작"));
        break;
      case 'x': case ' ': running = false; stopMotors(); Serial.println(F("정지")); break;
      case 'w': calWhite(); break;
      case 'c': calSweep(); break;
      case 'p': printTable(); printValues(); break;
      case 'v': verbose = !verbose; break;
      case 'u':
        pullup = !pullup; setPullup();
        running = false; stopMotors(); haveWhite = false; haveSweep = false;
        Serial.println(pullup ? F("내부 풀업 켬 (A0~A5). w, c 를 다시 하세요") : F("내부 풀업 끔. w, c 를 다시 하세요"));
        break;
      case '+': case '=': baseSpeed = min(baseSpeed + 5, 255); Serial.print(F("기본 속도 ")); Serial.println(baseSpeed); break;
      case '-': case '_': baseSpeed = max(baseSpeed - 5, 0); Serial.print(F("기본 속도 ")); Serial.println(baseSpeed); break;
      case 'm': minRun = max(minRun - 5, 0);   if (baseSpeed < minRun) baseSpeed = minRun; Serial.print(F("최소 구동 PWM ")); Serial.println(minRun); break;
      case 'M': minRun = min(minRun + 5, 255); if (baseSpeed < minRun) baseSpeed = minRun; Serial.print(F("최소 구동 PWM ")); Serial.println(minRun); break;
      case '<': case ',': maxOut = max(maxOut - 5, minRun); Serial.print(F("최대 PWM ")); Serial.println(maxOut); break;
      case '>': case '.': maxOut = min(maxOut + 5, 255);    Serial.print(F("최대 PWM ")); Serial.println(maxOut); break;
      case 'k': Kp = max(Kp - 2.0, 0.0); Serial.print(F("Kp ")); Serial.println(Kp, 1); break;
      case 'K': Kp = Kp + 2.0;           Serial.print(F("Kp ")); Serial.println(Kp, 1); break;
      case 'd': Kd = max(Kd - 0.01, 0.0); Serial.print(F("Kd ")); Serial.println(Kd, 2); break;
      case 'D': Kd = Kd + 0.01;           Serial.print(F("Kd ")); Serial.println(Kd, 2); break;
      case '[': trimL -= 5; Serial.print(F("왼쪽 보정 ")); Serial.println(trimL); break;
      case ']': trimL += 5; Serial.print(F("왼쪽 보정 ")); Serial.println(trimL); break;
      default: break;  // Enter 등은 무시
    }
  }
}

void setup() {
  pinMode(PWM_L, OUTPUT); pinMode(DIR_L, OUTPUT);
  pinMode(PWM_R, OUTPUT); pinMode(DIR_R, OUTPUT);
  analogWrite(PWM_L, 0); analogWrite(PWM_R, 0);
  digitalWrite(DIR_L, DIR_FWD); digitalWrite(DIR_R, DIR_FWD);
  setPullup();
  for (int i = 0; i < NS; i++) {
    whiteV[i] = 0;
    farV[i] = 0;
    alive[i] = false;
  }
  Serial.begin(115200);
  Serial.println(F("라인트레이서(저속). 순서: 흰 바닥에서 w -> c 로 선 위를 좌우로 쓸기 -> v 로 확인 -> g"));
  Serial.println(F("+ - 속도, m M 최소 구동 PWM, k K Kp, d D Kd, u 풀업, x 정지"));
}

void loop() {
  handleSerial();

  unsigned long now = micros();
  if (now - lastLoop < LOOP_US) return;
  lastLoop = now;

  float x[NS];
  for (int i = 0; i < NS; i++) x[i] = normalize(i, readRaw(i));

  if (verbose && millis() - lastPrint >= 100) {
    lastPrint = millis();
    printValues();
  }
  if (!running) return;

  float sum = 0.0, wsum = 0.0;
  for (int i = 0; i < NS; i++) {
    sum += x[i];
    wsum += POS_S[i] * x[i];
  }

  int l, r;
  if (sum >= LOST_TH) {
    float e = wsum / sum;                       // 선 위치(칸). + = 선이 오른쪽
    if (lost) { prevE = e; dFilt = 0; }          // 선을 다시 찾았을 때 미분 튐 방지
    lost = false;
    float dE = (e - prevE) / ((float)LOOP_US / 1000000.0);
    dFilt = 0.7 * dFilt + 0.3 * dE;
    prevE = e;
    lastE = e;
    int steer = (int)(Kp * e + Kd * dFilt);
    steer = constrain(steer, -150, 150);
    l = baseSpeed + steer + trimL;              // 선이 오른쪽이면 왼쪽 바퀴를 빠르게 → 오른쪽으로 돈다
    r = baseSpeed - steer;
    int over = max(l, r) - maxOut;              // 바깥 바퀴가 최대를 넘으면 두 바퀴를 같이 낮춘다 (꺾는 정도는 그대로)
    if (over > 0) { l -= over; r -= over; }
  } else {
    if (!lost) { lost = true; lostSince = millis(); }
    if (millis() - lostSince > LOST_STOP_MS) {
      running = false;
      stopMotors();
      Serial.println(F("선을 잃어서 정지"));
      return;
    }
    int s = minRun + 10;                        // 마지막에 선이 있던 쪽으로 천천히 제자리 회전
    if (lastE >= 0) { l = s; r = -s; }
    else            { l = -s; r = s; }
  }
  drive(l, r);
}
