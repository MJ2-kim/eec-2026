// IR 센서 인식 여부만 확인하는 코드
// 시리얼 모니터 115200 baud
//
// 사용법
//  1) 로봇을 흰 바닥에 두고 아무것도 가리지 않은 채 전원(리셋)을 켠다.
//     처음 2초 동안 핀마다 기준값과 흔들림을 잰다.
//  2) 그다음 센서를 하나씩 손가락이나 검은 테이프로 가린다.
//  3) 반응한 핀이 "O"로 바뀌고, 처음 반응할 때 "A2 감지!" 같은 줄이 한 번 찍힌다.
//
// 표시
//  O  = 지금 반응 중 (기준값에서 THRESH 이상 변함)
//  .  = 반응 없음
//  ?  = 가리지 않았는데도 값이 크게 흔들림 → 연결 없는(떠 있는) 핀일 가능성
//  D핀 줄의 0/1이 가릴 때 바뀌면 디지털 출력 센서다
//  줄 끝의 [숫자]는 A0~A7의 지금 값(0~1023)이다
//  시리얼 모니터에 b를 보내면 기준값을 다시 잰다 (흰 바닥에 두고, 손을 떼고)

const uint8_t A_PINS[8] = {A0, A1, A2, A3, A4, A5, A6, A7};
const int THRESH = 150;        // 이만큼 변하면 "감지"
const int FLOAT_NOISE = 80;    // 기준 측정 중 흔들림이 이보다 크면 "?"

int baseVal[8];
int noise[8];
bool everHit[8];
uint8_t baseDig[13];

void measureBaseline() {
  Serial.println(F("기준값 측정 중... 센서를 가리지 마세요 (2초)"));

  int mn[8], mx[8];
  long sum[8];
  for (uint8_t i = 0; i < 8; i++) { mn[i] = 1023; mx[i] = 0; sum[i] = 0; everHit[i] = false; }
  const int N = 100;
  for (int n = 0; n < N; n++) {
    for (uint8_t i = 0; i < 8; i++) {
      int v = analogRead(A_PINS[i]);
      sum[i] += v;
      if (v < mn[i]) mn[i] = v;
      if (v > mx[i]) mx[i] = v;
    }
    delay(20);
  }
  for (uint8_t i = 0; i < 8; i++) {
    baseVal[i] = sum[i] / N;
    noise[i] = mx[i] - mn[i];
  }
  for (uint8_t p = 2; p <= 12; p++) baseDig[p] = digitalRead(p);

  Serial.println(F("핀   기준값  흔들림"));
  for (uint8_t i = 0; i < 8; i++) {
    Serial.print(F("A")); Serial.print(i);
    Serial.print(F("   ")); Serial.print(baseVal[i]);
    Serial.print(F("     ")); Serial.print(noise[i]);
    if (noise[i] > FLOAT_NOISE) Serial.print(F("   <- 떠 있는 핀일 수 있음"));
    else if (baseVal[i] < 5) Serial.print(F("   (0 고정: GND 쪽)"));
    else if (baseVal[i] > 1018) Serial.print(F("   (1023 고정: 5V 쪽)"));
    Serial.println();
  }
  Serial.println(F("이제 센서를 하나씩 가려 보세요"));
  Serial.println(F("A0 A1 A2 A3 A4 A5 A6 A7 | D2..D12 | [A0~A7 지금 값]"));
}

void setup() {
  Serial.begin(115200);
  for (uint8_t p = 2; p <= 12; p++) pinMode(p, INPUT);
  delay(1000);  // 리셋 직후 손을 뗄 시간
  measureBaseline();
}

void loop() {
  if (Serial.available() && Serial.read() == 'b') measureBaseline();
  int now[8];
  for (uint8_t i = 0; i < 8; i++) {
    int v = analogRead(A_PINS[i]);
    now[i] = v;
    bool hit = abs(v - baseVal[i]) >= THRESH && noise[i] <= FLOAT_NOISE;
    if (hit && !everHit[i]) {
      everHit[i] = true;
      Serial.print(F(">> A")); Serial.print(i);
      Serial.print(F(" 감지! (")); Serial.print(baseVal[i]);
      Serial.print(F(" -> ")); Serial.print(v); Serial.println(F(")"));
    }
    Serial.print(noise[i] > FLOAT_NOISE ? '?' : (hit ? 'O' : '.'));
    Serial.print(F("  "));
  }
  Serial.print(F("| "));
  for (uint8_t p = 2; p <= 12; p++) {
    uint8_t d = digitalRead(p);
    Serial.print(d);
    if (d != baseDig[p]) Serial.print('*');  // 기준과 달라진 디지털 핀 표시
  }
  Serial.print(F(" | ["));
  for (uint8_t i = 0; i < 8; i++) { Serial.print(now[i]); Serial.print(i < 7 ? ' ' : ']'); }
  Serial.println();
  delay(150);
}
