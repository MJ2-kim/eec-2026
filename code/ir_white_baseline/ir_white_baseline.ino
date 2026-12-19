// 흰 바닥 기준 + 검은 선 쓸기로 센서별 임계값 자동 설정 (A0~A7 전부 표시)
// 시리얼 모니터 115200 baud
//
// 사용법
//  1) 맵의 흰 바탕 위에 로봇을 올려놓고 리셋한다 (센서 밑에 검은 선이 없게, 손은 뗀다).
//     1초 뒤 1초 동안 A0~A7의 흰 바닥 값을 잰다.
//  2) 시리얼 모니터에 s를 보낸다. 13번 LED가 빠르게 깜빡이는 4초 동안
//     로봇을 좌우로 밀어서 모든 센서가 검은 선을 한 번씩 지나가게 한다.
//     핀마다 "흰 바닥에서 가장 크게 벗어난 값"을 찾고, 그 절반을 임계값으로 잡는다.
//  3) 그다음부터 핀마다 1(검은 선) / 0(흰 바닥) / -(센서 아님: 쓸어도 거의 안 변한 핀)이 나온다.
//  4) w = 흰 바닥 기준 다시 재기, s = 검은 선 쓸기 다시 하기, p = 핀별 값 표 출력
//  5) e = 실시간 출력을 멈추고 핀별 차이 결과를 출력, g = 실시간 출력 다시 시작
//  6) u = A0~A5 내부 풀업 켜기/끄기 (기본: 켬. 센서 보드에 풀업 저항이 없어서 켜야 동작함, A6·A7은 풀업 없음)
//     풀업을 바꾸면 w(흰 기준) → s(쓸기)를 다시 한다
//
// 이 코드를 돌려 보면 어느 A핀이 실제 센서인지도 같이 알 수 있다 ('-'가 아닌 핀).

const uint8_t NUM_PINS = 8;
const uint8_t PINS[NUM_PINS] = {A0, A1, A2, A3, A4, A5, A6, A7};

const int MIN_SWING = 40;   // 쓸었을 때 이보다 덜 변한 핀은 센서가 아닌 것으로 본다
const int HYST = 15;        // 경계 떨림 방지 여유폭
const unsigned long SWEEP_MS = 4000;
const uint8_t LED_PIN = 13;

int white[NUM_PINS];
int swing[NUM_PINS];   // 쓸기 중 흰 바닥에서 가장 크게 벗어난 양 (부호 포함)
int th[NUM_PINS];      // 임계값 = swing의 절반 (흰 바닥 기준 차이)
bool used[NUM_PINS];
bool onBlack[NUM_PINS];
bool swept = false;
bool running = true;
bool pullup = true;   // 기본으로 켬 (센서 보드에 풀업 저항이 없음). u로 전환

void applyPullup() {
  for (uint8_t i = 0; i < 6; i++) pinMode(PINS[i], pullup ? INPUT_PULLUP : INPUT);
  Serial.print(F("A0~A5 내부 풀업: "));
  Serial.println(pullup ? F("켬") : F("끔"));
}
   // e로 멈추고 g로 다시 시작

void measureWhite() {
  Serial.println(F("흰 바닥 기준 측정 중... 로봇을 움직이지 마세요"));
  long sum[NUM_PINS];
  for (uint8_t i = 0; i < NUM_PINS; i++) sum[i] = 0;
  const int N = 50;
  for (int n = 0; n < N; n++) {
    for (uint8_t i = 0; i < NUM_PINS; i++) sum[i] += analogRead(PINS[i]);
    digitalWrite(LED_PIN, (n / 5) % 2);
    delay(20);
  }
  digitalWrite(LED_PIN, LOW);
  for (uint8_t i = 0; i < NUM_PINS; i++) { white[i] = sum[i] / N; onBlack[i] = false; }
  swept = false;
  Serial.println(F("완료. 이제 s를 보내고 4초 동안 로봇을 좌우로 밀어 검은 선 위를 지나가게 하세요"));
}

void sweepBlack() {
  Serial.println(F("쓸기 시작! 4초 동안 좌우로 밀어 주세요"));
  for (uint8_t i = 0; i < NUM_PINS; i++) swing[i] = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < SWEEP_MS) {
    for (uint8_t i = 0; i < NUM_PINS; i++) {
      int d = analogRead(PINS[i]) - white[i];
      if (abs(d) > abs(swing[i])) swing[i] = d;
    }
    digitalWrite(LED_PIN, (millis() / 100) % 2);
  }
  digitalWrite(LED_PIN, LOW);
  for (uint8_t i = 0; i < NUM_PINS; i++) {
    used[i] = abs(swing[i]) >= MIN_SWING;
    th[i] = swing[i] / 2;   // 흰 바닥과 검은 선의 가운데
    onBlack[i] = false;
  }
  swept = true;
  printTable();
}

void printTable() {
  Serial.println(F("핀   흰바닥  검은선(최대)  임계값   판정"));
  for (uint8_t i = 0; i < NUM_PINS; i++) {
    Serial.print(F("A")); Serial.print(i);
    Serial.print(F("   ")); Serial.print(white[i]);
    Serial.print(F("     ")); Serial.print(white[i] + swing[i]);
    Serial.print(F("        ")); Serial.print(white[i] + th[i]);
    Serial.print(F("     ")); Serial.println(used[i] ? F("센서") : F("- (변화 없음)"));
  }
}

// e: 실시간 출력을 멈추고 핀별 차이 결과를 출력
void printResult() {
  Serial.println();
  Serial.println(F("===== 차이 결과 ====="));
  if (!swept) {
    // 쓸기 전이면 지금 값과 흰 바닥의 차이를 한 번 보여 준다
    Serial.println(F("핀   흰바닥  지금값  차이"));
    for (uint8_t i = 0; i < NUM_PINS; i++) {
      int v = analogRead(PINS[i]);
      Serial.print(F("A")); Serial.print(i);
      Serial.print(F("   ")); Serial.print(white[i]);
      Serial.print(F("     ")); Serial.print(v);
      Serial.print(F("     ")); Serial.println(v - white[i]);
    }
    Serial.println(F("(검은 선 차이를 보려면 s로 쓸기를 먼저 하세요)"));
  } else {
    Serial.println(F("핀   흰바닥  검은선  차이(검-흰)  임계값  판정"));
    uint8_t n = 0;
    for (uint8_t i = 0; i < NUM_PINS; i++) {
      Serial.print(F("A")); Serial.print(i);
      Serial.print(F("   ")); Serial.print(white[i]);
      Serial.print(F("     ")); Serial.print(white[i] + swing[i]);
      Serial.print(F("     ")); Serial.print(swing[i]);
      Serial.print(F("         ")); Serial.print(white[i] + th[i]);
      Serial.print(F("    "));
      if (used[i]) { Serial.println(F("센서")); n++; }
      else Serial.println(F("- (변화 없음)"));
    }
    Serial.print(F("센서로 판정된 핀: ")); Serial.print(n); Serial.println(F("개"));
  }
  Serial.println(F("실시간 출력을 멈췄습니다. 다시 보려면 g"));
  running = false;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  applyPullup();
  delay(1000);
  measureWhite();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'w') measureWhite();
    else if (c == 's') sweepBlack();
    else if (c == 'p' && swept) printTable();
    else if (c == 'e') printResult();
    else if (c == 'u') { pullup = !pullup; applyPullup(); delay(100); measureWhite(); }
    else if (c == 'g') { running = true; Serial.println(F("실시간 출력 다시 시작")); }
  }
  if (!running) return;

  bool any = false;
  for (uint8_t i = 0; i < NUM_PINS; i++) {
    int v = analogRead(PINS[i]);
    int d = v - white[i];
    if (!swept) {
      // 쓸기 전에는 흰 바닥 대비 차이만 보여 준다
      Serial.print(F("A")); Serial.print(i); Serial.print(':');
      Serial.print(d); Serial.print(F("  "));
      continue;
    }
    if (!used[i]) { Serial.print(F("-  ")); continue; }
    // 검은색 쪽으로 임계값을 넘었는지 (값이 커지는 센서/작아지는 센서 모두 처리)
    int x = (th[i] > 0) ? d : -d;
    int t = abs(th[i]);
    if (!onBlack[i] && x > t) onBlack[i] = true;
    else if (onBlack[i] && x < t - HYST) onBlack[i] = false;
    Serial.print(onBlack[i] ? '1' : '0');
    Serial.print(F("  "));
    if (onBlack[i]) any = true;
  }
  digitalWrite(LED_PIN, any ? HIGH : LOW);
  Serial.println();
  delay(100);
}
