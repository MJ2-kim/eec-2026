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

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  delay(1000);
  measureWhite();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'w') measureWhite();
    else if (c == 's') sweepBlack();
    else if (c == 'p' && swept) printTable();
  }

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
