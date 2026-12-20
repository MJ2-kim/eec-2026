// IR 센서 / 전원 자가진단 — 멀티미터 없이 아두이노로 확인할 수 있는 것만 검사
// 시리얼 모니터 115200 baud, 줄 끝 아무거나. 글자 하나 입력 후 Enter
// 모터는 돌리지 않는다 (D5, D6 = 0으로 고정)
//
// 키
//   v  아두이노 실제 전원 전압(VCC) 측정 — USB인지 배터리인지에 따라 다름
//   f  센서 출력이 떠 있는지(풀업 없음/선 끊김) 검사: 풀업 끔/켬 값 비교 + 흔들림
//   n  옆 신호선끼리 붙었는지(납땜 브리지) 검사: 한 핀을 LOW로 당기고 옆 핀 변화 확인 (A0~A5만)
//   s  5초 쓸기 검사: 센서 줄을 흰 바닥과 검은 선 위로 좌우로 지나가게 하면 센서별 판정
//   r  원시값·전압 계속 출력 (다시 r 누르면 멈춤)
//   a  v → f → n 순서로 한 번에
//
// 코드로 알 수 없는 것: LED가 켜졌는지, 배터리 전압(분배 저항이 없음), BMS·MOSFET 상태, 빈 저항 자리
//   → 이건 멀티미터와 눈으로 확인

const uint8_t NS = 7;
const uint8_t PIN_S[NS] = {A0, A1, A2, A3, A4, A5, A6};  // 오른쪽(A0) → 왼쪽(A6)
bool streamOn = false;
float vcc = 5.0;

// ATmega328P 내부 1.1 V 기준으로 VCC 계산 (오차 약 ±10 %)
float readVcc() {
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(3);
  long acc = 0;
  for (int k = 0; k < 8; k++) {
    ADCSRA |= _BV(ADSC);
    while (bit_is_set(ADCSRA, ADSC)) {}
    acc += ADC;
  }
  float raw = acc / 8.0;
  analogRead(A0);  // ADC 설정을 원래대로
  if (raw < 1) return 0;
  return 1.1 * 1023.0 / raw;
}

int readRaw(uint8_t pin) {
  analogRead(pin);
  return analogRead(pin);
}

void setPull(bool on) {
  for (int i = 0; i < NS; i++) {
    if (PIN_S[i] == A6) continue;   // A6는 풀업 없음
    pinMode(PIN_S[i], on ? INPUT_PULLUP : INPUT);
  }
  delay(5);
}

// 평균과 흔들림(최대-최소)
void sample(uint8_t pin, int n, float &mean, int &spread) {
  long acc = 0;
  int mn = 1023, mx = 0;
  for (int k = 0; k < n; k++) {
    int v = readRaw(pin);
    acc += v;
    if (v < mn) mn = v;
    if (v > mx) mx = v;
    delayMicroseconds(300);
  }
  mean = (float)acc / n;
  spread = mx - mn;
}

void pinName(int i) {
  Serial.print(F("A"));
  Serial.print(i);
  Serial.print(F("("));
  Serial.print(NS - i);       // 왼쪽부터 번호
  Serial.print(F("번)"));
}

void testVcc() {
  vcc = readVcc();
  Serial.print(F("[VCC] 아두이노 전원 약 "));
  Serial.print(vcc, 2);
  Serial.print(F(" V  -> "));
  if (vcc < 4.5) Serial.println(F("낮음. USB 전압이 낮거나 레귤레이터/배선 확인"));
  else if (vcc > 5.4) Serial.println(F("높음. 전원 확인"));
  else Serial.println(F("정상 범위"));
}

void testFloat() {
  Serial.println(F("[풀업/떠있음 검사] 센서를 움직이지 말고 흰 바닥 위에 두세요"));
  float m0[NS], m1[NS];
  int s0[NS], s1[NS];
  setPull(false);
  for (int i = 0; i < NS; i++) sample(PIN_S[i], 60, m0[i], s0[i]);
  setPull(true);
  for (int i = 0; i < NS; i++) sample(PIN_S[i], 60, m1[i], s1[i]);
  setPull(false);
  Serial.println(F("핀       풀업끔(평균/흔들림)  풀업켬(평균/흔들림)  판정"));
  for (int i = 0; i < NS; i++) {
    pinName(i);
    Serial.print(F("   "));
    Serial.print(m0[i], 0); Serial.print('/'); Serial.print(s0[i]);
    Serial.print(F(" (")); Serial.print(m0[i] * vcc / 1023.0, 2); Serial.print(F("V)"));
    Serial.print(F("   "));
    if (PIN_S[i] == A6) Serial.print(F("(A6 풀업 없음)"));
    else { Serial.print(m1[i], 0); Serial.print('/'); Serial.print(s1[i]); }
    Serial.print(F("   "));
    if (m0[i] > 1015 && s0[i] < 6) Serial.println(F("1023 고정: 출력이 5V에 붙음/센서 안 켜짐"));
    else if (m0[i] < 8 && s0[i] < 6) Serial.println(F("0 고정: GND 단락 의심"));
    else if (s0[i] > 40) Serial.println(F("값이 크게 흔들림: 선이 떠 있음(풀업 저항 없음/끊김) 의심"));
    else if (PIN_S[i] != A6 && (m1[i] - m0[i]) > 300) Serial.println(F("풀업에 따라 크게 바뀜: 보드에 부하 저항이 없을 가능성"));
    else Serial.println(F("안정"));
  }
}

void testNeighbor() {
  Serial.println(F("[옆 핀 단락 검사] A0~A5. 센서를 움직이지 마세요"));
  setPull(true);
  bool any = false;
  for (int i = 0; i < 6; i++) {
    for (int j = i - 1; j <= i + 1; j += 2) {
      if (j < 0 || j > 5) continue;
      float before, after;
      int sp;
      sample(PIN_S[j], 20, before, sp);
      pinMode(PIN_S[i], OUTPUT);
      digitalWrite(PIN_S[i], LOW);     // LOW로만 당긴다 (HIGH는 센서와 충돌할 수 있어 쓰지 않음)
      delay(2);
      sample(PIN_S[j], 20, after, sp);
      pinMode(PIN_S[i], INPUT_PULLUP);
      delay(2);
      if (before - after > 400) {
        any = true;
        Serial.print(F("  단락 의심: "));
        pinName(i); Serial.print(F(" 을 LOW로 하면 ")); pinName(j);
        Serial.print(F(" 이 ")); Serial.print(before, 0); Serial.print(F(" -> ")); Serial.println(after, 0);
      }
    }
  }
  setPull(false);
  if (!any) Serial.println(F("  옆 핀끼리 붙은 곳 없음"));
}

void testSweep() {
  Serial.println(F("[쓸기 검사] 5초 동안 센서 줄을 흰 바닥과 검은 선 위로 좌우로 여러 번 지나가게 하세요 (풀업 끔)"));
  setPull(false);
  int mn[NS], mx[NS];
  for (int i = 0; i < NS; i++) { mn[i] = 1023; mx[i] = 0; }
  unsigned long t0 = millis();
  while (millis() - t0 < 5000UL) {
    for (int i = 0; i < NS; i++) {
      int v = readRaw(PIN_S[i]);
      if (v < mn[i]) mn[i] = v;
      if (v > mx[i]) mx[i] = v;
    }
  }
  int best = 0;
  for (int i = 0; i < NS; i++) if (mx[i] - mn[i] > best) best = mx[i] - mn[i];
  Serial.println(F("핀       최소   최대   차이   판정"));
  for (int i = 0; i < NS; i++) {
    int sw = mx[i] - mn[i];
    pinName(i);
    Serial.print(F("   ")); Serial.print(mn[i]);
    Serial.print(F("   ")); Serial.print(mx[i]);
    Serial.print(F("   ")); Serial.print(sw);
    Serial.print(F("   "));
    if (sw < 40) Serial.println(F("반응 없음 (센서/LED 죽음 또는 선 끊김)"));
    else if (sw < 200) Serial.println(F("약함 (높이, LED 밝기, 납땜 확인)"));
    else if (best > 0 && sw < best / 2) Serial.println(F("다른 센서의 절반 이하 (상대적으로 약함)"));
    else Serial.println(F("정상"));
  }
}

void streamRaw() {
  for (int i = NS - 1; i >= 0; i--) {   // 왼쪽부터 출력
    int v = readRaw(PIN_S[i]);
    Serial.print(v);
    Serial.print(F("("));
    Serial.print(v * vcc / 1023.0, 2);
    Serial.print(F("V) "));
  }
  Serial.println();
}

void setup() {
  pinMode(5, OUTPUT); pinMode(6, OUTPUT);
  pinMode(8, OUTPUT); pinMode(9, OUTPUT);
  analogWrite(5, 0); analogWrite(6, 0);   // 모터 정지
  setPull(false);
  Serial.begin(115200);
  delay(100);
  Serial.println(F("IR/전원 자가진단. v VCC, f 떠있음, n 옆핀 단락, s 쓸기 검사, r 계속 출력, a 한번에"));
  testVcc();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'v') testVcc();
    else if (c == 'f') testFloat();
    else if (c == 'n') testNeighbor();
    else if (c == 's') testSweep();
    else if (c == 'r') { streamOn = !streamOn; if (streamOn) Serial.println(F("왼쪽(A6)부터 원시값(전압)")); }
    else if (c == 'a') { testVcc(); testFloat(); testNeighbor(); }
  }
  if (streamOn) {
    streamRaw();
    delay(150);
  }
}
