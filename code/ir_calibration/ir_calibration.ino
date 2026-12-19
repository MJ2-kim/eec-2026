// IR 라인 센서 캘리브레이션 — 라인트레이서 (Arduino Pro Mini 5V)
// 핀맵(참고 주행 코드 기준): 센서 A0 = 맨 오른쪽 … A3 = 가운데 … A6 = 맨 왼쪽.
// 아래 배열은 왼쪽 → 오른쪽 순서라 A6부터 적는다.
//
// 사용법
//  1) 업로드 후 시리얼 모니터를 115200 baud로 연다.
//  2) 전원을 켜면 LED(13번)가 빠르게 깜빡이는 동안 5초간 캘리브레이션한다.
//     이때 로봇을 손으로 좌우로 밀어서 모든 센서가 흰 바닥과 검은 선을 한 번씩 지나가게 한다.
//     (AUTO_SPIN을 1로 바꾸면 모터로 제자리 회전하며 자동으로 한다)
//  3) 끝나면 센서별 최소/최대가 EEPROM에 저장되고, 다음 전원부터는 저장값을 불러온다.
//  4) 시리얼 명령: c = 다시 캘리브레이션, p = 저장값 출력, r = 저장값 지우기
//
// 출력: 센서별 정규화 값(0 = 흰색, 1000 = 검은색)과 선 위치(0 ~ 6000, 가운데 3000)

#include <EEPROM.h>

const uint8_t NUM_SENSORS = 7;
const uint8_t SENSOR_PINS[NUM_SENSORS] = {A6, A5, A4, A3, A2, A1, A0};  // 왼쪽 → 오른쪽

const unsigned long CAL_TIME_MS = 5000;  // 캘리브레이션 시간
const int MIN_RANGE = 50;                // 최대-최소 차가 이보다 작으면 센서 이상으로 표시

// 검은 선에서 analogRead 값이 더 작게 나오는 센서면 true로 바꾼다.
// (보통 IR 반사형은 검은색에서 반사가 적어 값이 커진다 → false)
const bool DARK_IS_LOW = false;

// ---- 선택: 모터로 자동 회전하며 캘리브레이션 ----
// 우리 보드 연결에 맞게 핀 번호를 바꾼 뒤 AUTO_SPIN을 1로 바꾼다.
#define AUTO_SPIN 0
const uint8_t DIR1_PIN = 8, PWM1_PIN = 5;  // 왼쪽 모터 (참고 주행 코드 기준)
const uint8_t DIR2_PIN = 9, PWM2_PIN = 6;  // 오른쪽 모터 (참고 주행 코드 기준)
const uint8_t SPIN_PWM = 90;               // 회전 세기 (0~255)

const uint8_t LED_PIN = 13;
const uint16_t EEPROM_MAGIC = 0xCA1B;

int calMin[NUM_SENSORS];
int calMax[NUM_SENSORS];
unsigned int lastPosition = 3000;

// ---------------- 모터 ----------------
void motorsStop() {
#if AUTO_SPIN
  analogWrite(PWM1_PIN, 0);
  analogWrite(PWM2_PIN, 0);
#endif
}

void spin(bool clockwise) {
#if AUTO_SPIN
  // 방향을 바꾸기 전에 PWM을 먼저 0으로 내리고 잠깐 기다린다 (데드타임 여유)
  analogWrite(PWM1_PIN, 0);
  analogWrite(PWM2_PIN, 0);
  delay(5);
  digitalWrite(DIR1_PIN, clockwise ? HIGH : LOW);
  digitalWrite(DIR2_PIN, clockwise ? LOW : HIGH);  // 두 바퀴 반대 방향 → 제자리 회전
  analogWrite(PWM1_PIN, SPIN_PWM);
  analogWrite(PWM2_PIN, SPIN_PWM);
#else
  (void)clockwise;
#endif
}

// ---------------- 캘리브레이션 ----------------
void calibrate() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    calMin[i] = 1023;
    calMax[i] = 0;
  }

  Serial.println(F("캘리브레이션 시작: 로봇을 선 위로 좌우로 움직이세요"));
  unsigned long start = millis();
  bool cw = true;
  unsigned long lastFlip = start;
  spin(cw);

  while (millis() - start < CAL_TIME_MS) {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      int v = analogRead(SENSOR_PINS[i]);
      if (v < calMin[i]) calMin[i] = v;
      if (v > calMax[i]) calMax[i] = v;
    }
    // 0.6초마다 회전 방향을 바꿔서 선 양쪽을 왕복한다
    if (millis() - lastFlip > 600) {
      cw = !cw;
      spin(cw);
      lastFlip = millis();
    }
    digitalWrite(LED_PIN, (millis() / 100) % 2);
  }
  motorsStop();
  digitalWrite(LED_PIN, LOW);

  saveCalibration();
  printCalibration();
}

bool sensorOk(uint8_t i) { return calMax[i] - calMin[i] >= MIN_RANGE; }

void printCalibration() {
  Serial.println(F("센서  최소  최대  범위"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(F("S")); Serial.print(i);
    Serial.print(F("   ")); Serial.print(calMin[i]);
    Serial.print(F("   ")); Serial.print(calMax[i]);
    Serial.print(F("   ")); Serial.print(calMax[i] - calMin[i]);
    if (!sensorOk(i)) Serial.print(F("  <- 범위 작음: 선을 안 지났거나 센서 확인"));
    Serial.println();
  }
}

// ---------------- EEPROM ----------------
void saveCalibration() {
  int addr = 0;
  EEPROM.put(addr, EEPROM_MAGIC); addr += sizeof(EEPROM_MAGIC);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    EEPROM.put(addr, calMin[i]); addr += sizeof(int);
    EEPROM.put(addr, calMax[i]); addr += sizeof(int);
  }
  Serial.println(F("EEPROM에 저장했습니다"));
}

bool loadCalibration() {
  int addr = 0;
  uint16_t magic;
  EEPROM.get(addr, magic); addr += sizeof(magic);
  if (magic != EEPROM_MAGIC) return false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    EEPROM.get(addr, calMin[i]); addr += sizeof(int);
    EEPROM.get(addr, calMax[i]); addr += sizeof(int);
  }
  return true;
}

void clearCalibration() {
  EEPROM.put(0, (uint16_t)0xFFFF);
  Serial.println(F("저장값을 지웠습니다. 다음 전원에서 다시 캘리브레이션합니다"));
}

// ---------------- 읽기 ----------------
// 0 = 흰색, 1000 = 검은색
int readNormalized(uint8_t i) {
  int raw = analogRead(SENSOR_PINS[i]);
  int range = calMax[i] - calMin[i];
  if (range < MIN_RANGE) return 0;  // 이상 센서는 계산에서 뺀다
  long v = (long)(raw - calMin[i]) * 1000L / range;
  v = constrain(v, 0, 1000);
  if (DARK_IS_LOW) v = 1000 - v;
  return (int)v;
}

// 가중평균 선 위치: 0(맨 왼쪽 S0) ~ 6000(맨 오른쪽 S6), 가운데 3000
unsigned int readLine(int *vals) {
  long weighted = 0, sum = 0;
  bool onLine = false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int v = readNormalized(i);
    vals[i] = v;
    if (v > 200) onLine = true;
    if (v > 50) {  // 작은 잡음은 무시
      weighted += (long)v * (i * 1000L);
      sum += v;
    }
  }
  if (!onLine || sum == 0) {
    // 선을 놓치면 마지막으로 본 쪽 끝 값을 돌려준다 (복귀 방향 판단용)
    return (lastPosition < 3000) ? 0 : (NUM_SENSORS - 1) * 1000;
  }
  lastPosition = weighted / sum;
  return lastPosition;
}

// ---------------- 메인 ----------------
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
#if AUTO_SPIN
  pinMode(DIR1_PIN, OUTPUT); pinMode(PWM1_PIN, OUTPUT);
  pinMode(DIR2_PIN, OUTPUT); pinMode(PWM2_PIN, OUTPUT);
  motorsStop();
#endif
  delay(500);

  if (loadCalibration()) {
    Serial.println(F("저장된 캘리브레이션 값을 불러왔습니다 (다시 하려면 c)"));
    printCalibration();
  } else {
    delay(1500);  // 로봇을 선 위에 올려놓을 시간
    calibrate();
  }
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') calibrate();
    else if (c == 'p') printCalibration();
    else if (c == 'r') clearCalibration();
  }

  int vals[NUM_SENSORS];
  unsigned int pos = readLine(vals);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(vals[i]);
    Serial.print('\t');
  }
  Serial.print(F("pos="));
  Serial.print(pos);
  Serial.print(F("  err="));
  Serial.println((int)pos - 3000);  // PID에 넣을 오차 (음수 = 선이 왼쪽)
  delay(50);
}
