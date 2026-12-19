// 흰 바닥 기준 자동 설정 → 검은 선 인식
// 시리얼 모니터 115200 baud
//
// 사용법
//  1) 맵의 흰 바탕 위에 로봇을 올려놓는다. 센서 아래에 검은 선이 없게 한다.
//  2) 리셋 버튼을 누르거나 전원을 켠다 (시리얼 모니터를 열어도 리셋된다).
//     1초 뒤 1초 동안 센서마다 흰 바닥 값을 재서 기준으로 삼는다. 이때 손을 떼고 로봇을 움직이지 않는다.
//  3) 그다음부터 흰 바닥 값에서 DELTA 이상 달라지면 "검은 선"(1)으로 인식한다.
//     어떤 센서든 선을 보면 13번 LED가 켜진다.
//  4) 시리얼 모니터에 w를 보내면 그 자리에서 흰 바닥 기준을 다시 잰다.
//
// 반응이 확인된 핀은 A1, A3, A4. 도통 확인으로 다른 센서 핀이 나오면 SENSOR_PINS에 추가한다.
// 왼쪽 센서부터 오른쪽 순서로 적는다.

const uint8_t NUM_SENSORS = 3;
const uint8_t SENSOR_PINS[NUM_SENSORS] = {A1, A3, A4};

const int DELTA = 150;  // 흰 바닥 값에서 이만큼 달라지면 검은 선
const int HYST = 40;    // 검은 선에서 흰 바닥으로 돌아올 때 여유폭 (판정 떨림 방지)
const uint8_t LED_PIN = 13;

int white[NUM_SENSORS];
int noise[NUM_SENSORS];
bool onBlack[NUM_SENSORS];

void measureWhite() {
  Serial.println(F("흰 바닥 기준 측정 중... 로봇을 움직이지 마세요"));
  long sum[NUM_SENSORS];
  int mn[NUM_SENSORS], mx[NUM_SENSORS];
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { sum[i] = 0; mn[i] = 1023; mx[i] = 0; onBlack[i] = false; }

  const int N = 50;
  for (int n = 0; n < N; n++) {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      int v = analogRead(SENSOR_PINS[i]);
      sum[i] += v;
      if (v < mn[i]) mn[i] = v;
      if (v > mx[i]) mx[i] = v;
    }
    digitalWrite(LED_PIN, (n / 5) % 2);  // 측정 중 LED 깜빡임
    delay(20);
  }
  digitalWrite(LED_PIN, LOW);

  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    white[i] = sum[i] / N;
    noise[i] = mx[i] - mn[i];
    Serial.print(F("S")); Serial.print(i);
    Serial.print(F(" 흰 바닥 = ")); Serial.print(white[i]);
    Serial.print(F("  흔들림 = ")); Serial.print(noise[i]);
    if (noise[i] > DELTA / 2) Serial.print(F("  <- 흔들림이 커요: 센서나 연결 확인"));
    Serial.println();
  }
  Serial.println(F("기준 설정 완료. 이제 검은 선을 인식합니다 (1 = 검은 선)"));
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  delay(1000);  // 리셋 직후 손을 뗄 시간
  measureWhite();
}

void loop() {
  if (Serial.available() && Serial.read() == 'w') measureWhite();

  bool any = false;
  long sum = 0, cnt = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int v = analogRead(SENSOR_PINS[i]);
    int diff = abs(v - white[i]);  // 검은색에서 값이 커지든 작아지든 상관없이 차이로 판정
    if (!onBlack[i] && diff > DELTA) onBlack[i] = true;
    else if (onBlack[i] && diff < DELTA - HYST) onBlack[i] = false;

    Serial.print(onBlack[i] ? '1' : '0');
    Serial.print(F("("));
    Serial.print(v);
    Serial.print(F(")  "));
    if (onBlack[i]) { any = true; sum += i; cnt++; }
  }
  digitalWrite(LED_PIN, any ? HIGH : LOW);

  Serial.print(F("pos="));
  if (cnt) Serial.println((float)sum / cnt, 2);   // 0 = 맨 왼쪽 센서
  else Serial.println(F("-1 (선 없음)"));
  delay(100);
}
