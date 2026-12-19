// IR 센서 7개 측정 (예시 주행 코드 핀맵 기준) + 예시 코드용 임계값 자동 계산
// 시리얼 모니터 115200 baud
//
// 핀맵 (예시 주행 코드와 같음)
//   IR[0] = A0 = 맨 오른쪽, IR[3] = A3 = 가운데, IR[6] = A6 = 맨 왼쪽
//   화면에는 왼쪽 → 오른쪽(A6 … A0) 순서로 보여 준다
//
// 사용법
//  1) 흰 바닥에 올리고 리셋 → 1초 뒤 흰 바닥 값을 잰다 (손 떼기)
//  2) s → 4초 동안 좌우로 밀어서 7개 센서가 모두 검은 선을 지나가게 한다
//  3) e → 실시간 출력을 멈추고 센서별 결과 표 + 예시 코드에 붙여 넣을 임계값 두 줄을 출력
//  4) g = 실시간 출력 다시 시작, w = 흰 바닥 다시 재기
//     u = A0~A5 내부 풀업 켜기/끄기 (기본: 끔 = 예시 코드와 같은 조건, A6은 풀업 없음)
//
// 실시간 출력: 센서마다 원시값(0~1023)과 판정(# 검은 선 / . 흰 바닥)

const uint8_t N = 7;
const uint8_t PIN[N] = {A0, A1, A2, A3, A4, A5, A6};  // IR[0]~IR[6], 예시 코드와 같은 순서

const int MIN_SWING = 40;            // 쓸었을 때 이보다 덜 변하면 "반응 없음"
const unsigned long SWEEP_MS = 4000;
const uint8_t LED_PIN = 13;

int whiteRaw[N], blackRaw[N];
bool swept = false, running = true, pullup = false;

int readAvg(uint8_t pin) {
  long s = 0;
  for (uint8_t k = 0; k < 4; k++) s += analogRead(pin);
  return s / 4;
}

void applyPullup() {
  for (uint8_t i = 0; i < 6; i++) pinMode(PIN[i], pullup ? INPUT_PULLUP : INPUT);
  pinMode(PIN[6], INPUT);
  Serial.print(F("A0~A5 내부 풀업: "));
  if (pullup) Serial.println(F("켬"));
  else Serial.println(F("끔 (예시 코드와 같은 조건)"));
}

void measureWhite() {
  Serial.println(F("흰 바닥 측정 중... 움직이지 마세요"));
  long s[N];
  for (uint8_t i = 0; i < N; i++) s[i] = 0;
  for (int n = 0; n < 50; n++) {
    for (uint8_t i = 0; i < N; i++) s[i] += analogRead(PIN[i]);
    digitalWrite(LED_PIN, (n / 5) % 2);
    delay(20);
  }
  digitalWrite(LED_PIN, LOW);
  for (uint8_t i = 0; i < N; i++) { whiteRaw[i] = s[i] / 50; blackRaw[i] = whiteRaw[i]; }
  swept = false;
  Serial.println(F("완료. s를 보내고 4초 동안 검은 선 위를 왔다 갔다 하세요"));
}

void sweep() {
  Serial.println(F("쓸기 시작 (4초)"));
  int far[N];
  for (uint8_t i = 0; i < N; i++) far[i] = whiteRaw[i];
  unsigned long t0 = millis();
  while (millis() - t0 < SWEEP_MS) {
    for (uint8_t i = 0; i < N; i++) {
      int v = analogRead(PIN[i]);
      if (abs(v - whiteRaw[i]) > abs(far[i] - whiteRaw[i])) far[i] = v;
    }
    digitalWrite(LED_PIN, (millis() / 100) % 2);
  }
  digitalWrite(LED_PIN, LOW);
  for (uint8_t i = 0; i < N; i++) blackRaw[i] = far[i];
  swept = true;
  Serial.println(F("쓸기 완료. e로 결과를 보세요"));
}

// 예시 코드의 정규화: IR = (1023 - raw) / 1023
float norm(int raw) { return (1023.0 - raw) / 1023.0; }

void result() {
  Serial.println();
  Serial.println(F("===== IR 측정 결과 (왼쪽 → 오른쪽) ====="));
  Serial.println(F("위치    핀   IR번호  흰바닥  검은선  차이   판정"));
  int okCount = 0;
  for (int i = N - 1; i >= 0; i--) {
    int d = blackRaw[i] - whiteRaw[i];
    bool good = abs(d) >= MIN_SWING;
    if (good) okCount++;
    if (i == 0) Serial.print(F("오른쪽끝"));
    else if (i == 3) Serial.print(F("가운데"));
    else if (i == 6) Serial.print(F("왼쪽끝"));
    else Serial.print(F("-"));
    Serial.print(F("\tA")); Serial.print(i);
    Serial.print(F("   IR[")); Serial.print(i); Serial.print(F("]   "));
    Serial.print(whiteRaw[i]); Serial.print(F("\t")); Serial.print(blackRaw[i]);
    Serial.print(F("\t")); Serial.print(d); Serial.print(F("\t"));
    if (good) Serial.println(F("정상"));
    else Serial.println(F("반응 없음"));
  }
  Serial.print(F("정상 센서: "));
  Serial.print(okCount);
  Serial.println(F(" / 7"));
  if (!swept) Serial.println(F("(아직 s로 쓸기를 안 해서 검은선 값이 흰바닥과 같아요)"));

  // 예시 주행 코드에 붙여 넣을 임계값 (IR[0]~IR[6] 순서)
  // min = 흰색 쪽에서 20 % 안쪽, max = 검은색 쪽에서 20 % 안쪽
  Serial.println();
  Serial.println(F("예시 주행 코드(linetracer_test.ino)에 붙여 넣을 줄:"));
  float mn[N], mx[N];
  for (uint8_t i = 0; i < N; i++) {
    float w = norm(whiteRaw[i]), b = norm(blackRaw[i]);
    float r = b - w;
    mn[i] = w + 0.2 * r;
    mx[i] = b - 0.2 * r;
  }
  Serial.print(F("const float ir_thres_min[7] = {"));
  for (uint8_t i = 0; i < N; i++) { Serial.print(mn[i], 2); if (i < N - 1) Serial.print(','); }
  Serial.println(F("};"));
  Serial.print(F("const float ir_thres_max[7] = {"));
  for (uint8_t i = 0; i < N; i++) { Serial.print(mx[i], 2); if (i < N - 1) Serial.print(','); }
  Serial.println(F("};"));
  Serial.println(F("주의: 검은선 값이 흰바닥보다 크게 나온 센서는 min > max가 되어 예시 코드에서 거꾸로 동작해요"));
  Serial.println(F("실시간 출력을 멈췄습니다. 다시 보려면 g"));
  running = false;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  applyPullup();
  delay(1000);
  for (uint8_t i = 0; i < 5; i++) analogRead(A0);  // 첫 ADC 값 버리기
  measureWhite();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's') sweep();
    else if (c == 'e') result();
    else if (c == 'g') running = true;
    else if (c == 'w') measureWhite();
    else if (c == 'u') { pullup = !pullup; applyPullup(); delay(100); measureWhite(); }
  }
  if (!running) return;

  // 왼쪽(A6) → 오른쪽(A0) 순서로 출력
  for (int i = N - 1; i >= 0; i--) {
    int v = readAvg(PIN[i]);
    bool black = false;
    if (swept && abs(blackRaw[i] - whiteRaw[i]) >= MIN_SWING) {
      int mid = (whiteRaw[i] + blackRaw[i]) / 2;
      black = (blackRaw[i] > whiteRaw[i]) ? (v > mid) : (v < mid);
    }
    Serial.print(F("A")); Serial.print(i); Serial.print(':');
    Serial.print(v);
    if (black) Serial.print(F("# "));
    else Serial.print(F(".  "));
  }
  Serial.println();
  delay(120);
}
