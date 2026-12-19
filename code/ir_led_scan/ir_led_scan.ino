// IR LED(발광부)를 켜는 아두이노 핀 찾기
// 주의: D핀을 하나씩 HIGH로 만든다. 모터 DIR/PWM 핀이 섞여 있을 수 있으니
//       반드시 배터리를 빼고 FTDI 전원만으로 실행한다 (모터 전원 VM이 없으면 모터는 안 돈다).
// 시리얼 모니터 115200 baud
//
// 사용법
//  1) 로봇을 흰 바닥에 올리고, 손을 떼고 업로드한다.
//  2) D2~D13을 하나씩 HIGH → LOW로 바꿔 보면서 A0~A7 값이 얼마나 변하는지 출력한다.
//  3) 특정 D핀을 HIGH로 했을 때 여러 A핀 값이 크게 변하면 그 D핀이 IR LED를 켜는 핀이다.
//     폰 전면 카메라로 센서를 비추고 있으면 그 순간 LED가 켜지는 것도 볼 수 있다.
//  4) 시리얼 모니터에 r을 보내면 다시 검사한다.

const uint8_t A_PINS[8] = {A0, A1, A2, A3, A4, A5, A6, A7};

void readAll(int *v) {
  for (uint8_t i = 0; i < 8; i++) {
    long s = 0;
    for (uint8_t k = 0; k < 8; k++) s += analogRead(A_PINS[i]);
    v[i] = s / 8;
  }
}

void scan() {
  for (uint8_t p = 2; p <= 13; p++) pinMode(p, INPUT);
  delay(200);
  int base[8];
  readAll(base);
  Serial.println(F("기준(모든 D핀 입력 상태) A0~A7:"));
  for (uint8_t i = 0; i < 8; i++) { Serial.print(base[i]); Serial.print('\t'); }
  Serial.println();
  Serial.println(F("D핀  HIGH일 때 A0~A7 변화량                     합계"));

  uint8_t bestPin = 0; long bestSum = 0;
  for (uint8_t p = 2; p <= 13; p++) {
    pinMode(p, OUTPUT);
    digitalWrite(p, HIGH);
    delay(300);                 // 폰 카메라로 볼 시간
    int v[8];
    readAll(v);
    digitalWrite(p, LOW);
    pinMode(p, INPUT);

    long sum = 0;
    Serial.print(F("D")); Serial.print(p); Serial.print(F("   "));
    for (uint8_t i = 0; i < 8; i++) {
      int d = v[i] - base[i];
      sum += abs(d);
      Serial.print(d); Serial.print('\t');
    }
    Serial.println(sum);
    if (sum > bestSum) { bestSum = sum; bestPin = p; }
    delay(200);
  }

  Serial.println();
  if (bestSum > 100) {
    Serial.print(F("후보: D")); Serial.print(bestPin);
    Serial.print(F(" (변화 합계 ")); Serial.print(bestSum);
    Serial.println(F(") -> 이 핀이 IR LED를 켜는 핀일 가능성이 높아요"));
  } else {
    Serial.println(F("어느 D핀도 A핀 값을 크게 바꾸지 않았어요."));
    Serial.println(F("IR LED가 아두이노 핀이 아니라 전원(5V 커넥터 등)으로 켜지는 구조이거나, 전원이 안 들어온 상태예요."));
  }
  Serial.println(F("다시 검사하려면 r"));
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  scan();
}

void loop() {
  if (Serial.available() && Serial.read() == 'r') scan();
}
