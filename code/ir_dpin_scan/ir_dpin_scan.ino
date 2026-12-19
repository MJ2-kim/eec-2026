// 디지털 핀(D2~D12)에 연결된 IR 센서 찾기 (내부 풀업 사용)
// 시리얼 모니터 115200 baud
//
// 배경: A1, A3, A4는 내부 풀업을 켜면 흰 23 / 검 1006으로 잘 동작했다.
//       나머지 센서 4개는 A핀에서 반응이 없어서 D핀에 연결됐을 가능성이 있다.
//
// 주의: D핀에 내부 풀업(약 35 kΩ)을 켠다. 모터 드라이버의 DIR/PWM 입력이 D핀에 있으면
//       그 핀이 HIGH로 읽혀 모터가 돌 수 있다. 바퀴를 바닥에서 띄우거나 모터 선을 빼고 실행한다.
//
// 사용법
//  1) 업로드 후 4초 동안 로봇을 좌우로 밀어서 모든 센서가 흰 바닥과 검은 선을 지나가게 한다.
//     (또는 센서를 하나씩 손가락으로 가렸다 뗀다)
//  2) 시리얼 모니터에 e를 보내면 핀별로 0/1이 몇 번 바뀌었는지 요약한다.
//     바뀐 횟수가 2번 이상인 핀이 센서 후보다.
//  3) r = 기록 초기화 후 다시 시작

uint8_t lastVal[14];
uint16_t toggles[14];
uint8_t ones[14];   // 마지막 1초 동안 1이었던 비율 표시용

void resetLog() {
  for (uint8_t p = 2; p <= 12; p++) {
    pinMode(p, INPUT_PULLUP);
    toggles[p] = 0;
  }
  delay(50);
  for (uint8_t p = 2; p <= 12; p++) lastVal[p] = digitalRead(p);
  Serial.println(F("기록 시작: 로봇을 좌우로 밀거나 센서를 하나씩 가려 보세요. 끝나면 e"));
  Serial.println(F("D2 D3 D4 D5 D6 D7 D8 D9 D10 D11 D12"));
}

void summary() {
  Serial.println();
  Serial.println(F("===== D핀 결과 ====="));
  Serial.println(F("핀    바뀐 횟수   지금 값   판정"));
  for (uint8_t p = 2; p <= 12; p++) {
    Serial.print(F("D")); Serial.print(p);
    Serial.print(F("    ")); Serial.print(toggles[p]);
    Serial.print(F("          ")); Serial.print(digitalRead(p));
    Serial.print(F("        "));
    Serial.println(toggles[p] >= 2 ? F("센서 후보") : F("-"));
  }
  Serial.println(F("다시 하려면 r"));
}

void setup() {
  Serial.begin(115200);
  delay(500);
  resetLog();
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'e') { summary(); while (Serial.read() != 'r') {} resetLog(); }
    else if (c == 'r') resetLog();
  }
  for (uint8_t p = 2; p <= 12; p++) {
    uint8_t v = digitalRead(p);
    if (v != lastVal[p]) { toggles[p]++; lastVal[p] = v; }
  }
  static unsigned long t = 0;
  if (millis() - t > 150) {
    t = millis();
    for (uint8_t p = 2; p <= 12; p++) { Serial.print(lastVal[p]); Serial.print(p < 10 ? F("  ") : F("   ")); }
    Serial.println();
  }
}
