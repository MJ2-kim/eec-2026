// IR 센서 임계값을 직접 정해서 쓰는 코드
// 시리얼 모니터 115200 baud
//
// 순서
//  1) MODE를 0(측정 모드)으로 두고 업로드한다.
//     센서마다 흰 바닥 위 값과 검은 선 위 값을 읽어서 WHITE[], BLACK[]에 적는다.
//  2) 적은 값으로 임계값이 자동 계산된다: TH = (WHITE + BLACK) / 2
//  3) MODE를 1(판정 모드)로 바꾸고 다시 업로드한다.
//     센서마다 1(검은 선) / 0(흰 바닥)과 선 위치가 출력된다.
//
// 테스트로 반응이 확인된 핀은 A1, A3, A4. 도통 확인 결과가 나오면 SENSOR_PINS만 고친다.
// 왼쪽 센서부터 오른쪽 센서 순서로 적는다.

#define MODE 0  // 0 = 측정 모드(값 읽기), 1 = 판정 모드(임계값 사용)

const uint8_t NUM_SENSORS = 3;
const uint8_t SENSOR_PINS[NUM_SENSORS] = {A1, A3, A4};

// ▼ 측정 모드에서 읽은 값을 여기에 적는다 (센서 순서대로)
int WHITE[NUM_SENSORS] = {100, 100, 100};  // 흰 바닥 위 값
int BLACK[NUM_SENSORS] = {800, 800, 800};  // 검은 선 위 값

const int HYST = 30;  // 경계에서 0/1이 떨리지 않게 하는 여유폭

int TH[NUM_SENSORS];
bool state[NUM_SENSORS];
bool darkHigh[NUM_SENSORS];  // 검은색에서 값이 더 큰 센서인지

void setup() {
  Serial.begin(115200);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    TH[i] = (WHITE[i] + BLACK[i]) / 2;
    darkHigh[i] = BLACK[i] > WHITE[i];
    state[i] = false;
  }
#if MODE == 0
  Serial.println(F("측정 모드: 센서를 흰 바닥 / 검은 선 위에 번갈아 올리고 값을 적으세요"));
#else
  Serial.println(F("판정 모드: 센서별 임계값"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(F("S")); Serial.print(i);
    Serial.print(F(" 흰 ")); Serial.print(WHITE[i]);
    Serial.print(F(" / 검 ")); Serial.print(BLACK[i]);
    Serial.print(F(" -> TH ")); Serial.println(TH[i]);
    if (abs(BLACK[i] - WHITE[i]) < 100) Serial.println(F("   주의: 흰색과 검은색 차이가 작아요"));
  }
#endif
}

// 히스테리시스 판정: 임계값을 넘으면 1, 임계값보다 HYST만큼 내려와야 0
bool isBlack(uint8_t i, int v) {
  int x = darkHigh[i] ? v : -v;
  int t = darkHigh[i] ? TH[i] : -TH[i];
  if (!state[i] && x > t + HYST) state[i] = true;
  else if (state[i] && x < t - HYST) state[i] = false;
  return state[i];
}

void loop() {
#if MODE == 0
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(F("S")); Serial.print(i); Serial.print('=');
    Serial.print(analogRead(SENSOR_PINS[i]));
    Serial.print(F("  "));
  }
  Serial.println();
  delay(200);
#else
  long sum = 0, cnt = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int v = analogRead(SENSOR_PINS[i]);
    bool b = isBlack(i, v);
    Serial.print(b ? '1' : '0');
    Serial.print(' ');
    if (b) { sum += i; cnt++; }
  }
  // 선 위치: 검은 선을 본 센서 번호의 평균, -1이면 선 없음
  Serial.print(F(" pos="));
  if (cnt) Serial.println((float)sum / cnt, 2);
  else Serial.println(F("-1 (선 없음)"));
  delay(100);
#endif
}
