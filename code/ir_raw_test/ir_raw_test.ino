// IR 센서 원시값 확인용 (캘리브레이션 전 점검)
// A0~A7과 D2~D12를 함께 출력해서 센서가 실제로 어느 핀에 들어오는지 찾는다.
// 시리얼 모니터 115200 baud. 손가락이나 검은 테이프를 센서 앞에 대고 값이 바뀌는 핀을 찾으면 된다.

const uint8_t A_PINS[8] = {A0, A1, A2, A3, A4, A5, A6, A7};

void setup() {
  Serial.begin(115200);
  for (uint8_t p = 2; p <= 12; p++) pinMode(p, INPUT);
  Serial.println(F("A0..A7 (0~1023) | D2..D12 (0/1)"));
}

void loop() {
  for (uint8_t i = 0; i < 8; i++) {
    Serial.print(analogRead(A_PINS[i]));
    Serial.print('\t');
  }
  Serial.print(F("| "));
  for (uint8_t p = 2; p <= 12; p++) Serial.print(digitalRead(p));
  Serial.println();
  delay(200);
}
