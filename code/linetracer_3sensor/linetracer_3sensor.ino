// 라인트레이서 — 살아 있는 IR 센서 3개(A4, A3, A1)만 사용 / NN 승압 H-브리지 드라이버용
// 시리얼 모니터 115200 baud, 입력칸에 글자를 쓰고 Enter
//
// 예시 주행 코드를 그대로 쓰면 안 되는 이유 (우리 보드 기준)
//   1) 센서 출력에 풀업이 없어서 INPUT_PULLUP이 필요하다 (예시 코드는 켜지 않음)
//   2) 극성이 반대다: 우리는 흰색 = 낮은 값(약 25), 검정 = 높은 값(약 1006). 예시 코드는 반대로 가정
//   3) 센서 7개 중 A0, A2, A5(와 A6)는 반응이 없다
//   4) 예시 코드의 역회전 PWM += 255는 우리 드라이버와 맞지 않는다 → |PWM|을 그대로 쓴다
//
// 센서 위치 (가운데 A3 기준): A4 = 왼쪽 1칸, A3 = 가운데, A1 = 오른쪽 2칸
// 처음 시험할 때는 바퀴를 바닥에서 띄우고 한다. 시작하면 정지 상태이고 g를 눌러야 달린다.
//
// 키
//   g = 주행 시작   x 또는 스페이스 = 정지
//   w = 흰색 보정 (센서를 흰 바닥 위에 두고)   b = 검정 보정 (센서를 검은 선 위에 두고)
//   v = 센서 값 계속 출력 켜기/끄기   p = 지금 값 한 번 출력
//   + / - = 기본 속도 ±10   k / K = 방향 보정 세기(Kp) -5 / +5
//   [ / ] = 왼쪽 모터만 보정 -5 / +5 (똑바로 안 갈 때)

const uint8_t PWM_L = 5, DIR_L = 8;
const uint8_t PWM_R = 6, DIR_R = 9;
const bool DIR_FWD = 0;                 // 반대로 돌면 1로 바꾼다

const uint8_t PIN_S[3] = {A4, A3, A1};  // 왼쪽, 가운데, 오른쪽
const float POS_S[3] = {-1.0, 0.0, 2.0}; // 가운데 기준 위치(칸). + = 오른쪽

int whiteV[3] = {25, 25, 25};           // 흰색일 때 값 (w로 다시 측정)
int blackV[3] = {1000, 1000, 1000};     // 검정일 때 값 (b로 다시 측정)

int baseSpeed = 90;                     // 기본 속도 (0~255)
float Kp = 40.0;                        // 라인이 한 칸 벗어날 때 좌우 바퀴 차이 (PWM)
int trimL = 0;
const int SEARCH_PWM = 70;              // 라인을 잃었을 때 제자리 회전 속도
const float LOST_TH = 0.3;              // 세 센서 합이 이보다 작으면 라인을 잃은 것
const unsigned long LOST_STOP_MS = 1500; // 이 시간 동안 못 찾으면 정지
const unsigned long LOOP_US = 5000;     // 제어 주기 5 ms

bool running = false;
bool verbose = false;
bool lost = false;
float lastE = 0;
unsigned long lostSince = 0, lastLoop = 0, lastPrint = 0;
bool lastDirL = DIR_FWD, lastDirR = DIR_FWD;
int outL = 0, outR = 0;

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
  outL = l;
  outR = r;
  driveOne(PWM_L, DIR_L, l, lastDirL);
  driveOne(PWM_R, DIR_R, r, lastDirR);
}

void stopMotors() {
  drive(0, 0);
}

int readRaw(int i) {
  analogRead(PIN_S[i]);        // 채널 전환 직후 첫 값은 버린다
  return analogRead(PIN_S[i]);
}

float normalize(int i, int raw) {
  float span = (float)(blackV[i] - whiteV[i]);
  if (span < 50.0) span = 50.0;   // 보정이 잘못됐을 때 0으로 나누지 않게
  float x = (raw - whiteV[i]) / span;
  if (x < 0.0) x = 0.0;
  if (x > 1.0) x = 1.0;
  return x;                        // 흰색 0, 검정 1
}

void calibrate(bool white) {
  running = false;
  stopMotors();
  long acc[3] = {0, 0, 0};
  const int N = 50;
  for (int n = 0; n < N; n++) {
    for (int i = 0; i < 3; i++) acc[i] += readRaw(i);
    delay(5);
  }
  for (int i = 0; i < 3; i++) {
    int v = (int)(acc[i] / N);
    if (white) whiteV[i] = v; else blackV[i] = v;
  }
  Serial.print(white ? F("흰색 보정 완료  ") : F("검정 보정 완료  "));
  for (int i = 0; i < 3; i++) {
    Serial.print(white ? whiteV[i] : blackV[i]);
    Serial.print(' ');
  }
  Serial.println();
  for (int i = 0; i < 3; i++) {
    if (blackV[i] - whiteV[i] < 100) {
      Serial.print(F("주의: 센서 "));
      Serial.print(i);
      Serial.println(F("의 흰색/검정 차이가 100보다 작다 (아직 안 쟀거나 센서 불량)"));
    }
  }
}

void printValues() {
  Serial.print(F("raw L/C/R "));
  for (int i = 0; i < 3; i++) {
    Serial.print(readRaw(i));
    Serial.print(' ');
  }
  Serial.print(F(" 정규화 "));
  for (int i = 0; i < 3; i++) {
    Serial.print(normalize(i, readRaw(i)), 2);
    Serial.print(' ');
  }
  Serial.print(F(" 출력 L/R "));
  Serial.print(outL);
  Serial.print('/');
  Serial.print(outR);
  Serial.print(running ? F("  주행중") : F("  정지"));
  Serial.println();
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'g': running = true; lost = false; Serial.println(F("주행 시작")); break;
      case 'x': case ' ': running = false; stopMotors(); Serial.println(F("정지")); break;
      case 'w': calibrate(true); break;
      case 'b': calibrate(false); break;
      case 'v': verbose = !verbose; break;
      case 'p': printValues(); break;
      case '+': case '=': baseSpeed = min(baseSpeed + 10, 255); Serial.print(F("기본 속도 ")); Serial.println(baseSpeed); break;
      case '-': case '_': baseSpeed = max(baseSpeed - 10, 0);   Serial.print(F("기본 속도 ")); Serial.println(baseSpeed); break;
      case 'k': Kp = max(Kp - 5.0, 0.0); Serial.print(F("Kp ")); Serial.println(Kp, 1); break;
      case 'K': Kp = Kp + 5.0;           Serial.print(F("Kp ")); Serial.println(Kp, 1); break;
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
  for (int i = 0; i < 3; i++) pinMode(PIN_S[i], INPUT_PULLUP);  // 센서 출력에 풀업이 없어서 내부 풀업 사용
  Serial.begin(115200);
  Serial.println(F("라인트레이서(센서 3개). g 시작, x 정지, w 흰색 보정, b 검정 보정, v 값 출력, + - 속도, k K Kp"));
  Serial.println(F("순서: 센서를 흰 바닥에 두고 w -> 검은 선 위에 두고 b -> 바퀴 띄우고 v로 값 확인 -> g"));
}

void loop() {
  handleSerial();

  unsigned long now = micros();
  if (now - lastLoop < LOOP_US) return;
  lastLoop = now;

  float x[3];
  for (int i = 0; i < 3; i++) x[i] = normalize(i, readRaw(i));

  if (verbose && millis() - lastPrint >= 100) {
    lastPrint = millis();
    printValues();
  }
  if (!running) return;

  float sum = x[0] + x[1] + x[2];
  int l, r;
  if (sum >= LOST_TH) {
    lost = false;
    float e = 0.0;
    for (int i = 0; i < 3; i++) e += POS_S[i] * x[i];
    e /= sum;                         // 라인 위치(칸). + = 라인이 오른쪽
    lastE = e;
    int steer = (int)(Kp * e);
    l = baseSpeed + steer + trimL;    // 라인이 오른쪽이면 왼쪽 바퀴를 빠르게 → 오른쪽으로 돈다
    r = baseSpeed - steer;
  } else {
    if (!lost) { lost = true; lostSince = millis(); }
    if (millis() - lostSince > LOST_STOP_MS) {
      running = false;
      stopMotors();
      Serial.println(F("라인을 잃어서 정지"));
      return;
    }
    if (lastE >= 0) { l = SEARCH_PWM; r = -SEARCH_PWM; }   // 마지막에 라인이 있던 쪽으로 제자리 회전
    else            { l = -SEARCH_PWM; r = SEARCH_PWM; }
  }
  drive(l, r);
}
