// main4 = main6 커밋 a6ce482 시점 (속도 230, 직선 D 유지, 마커 감속 60 / 곡선 바깥 120 / 선 찾기 바깥 160)
// main6: main5 + 선 놓치면 제자리 회전 대신 곡선으로 찾기, 짧게 놓친 건 무시, 트랙1 넓은 검정 = 교차로
// 시간 값은 전부 실제 시간 x 8 (Timer0 분주비 8, PWM 약 7.8 kHz)

#include <EEPROM.h>

const uint8_t NUM_SENSORS = 7;

const uint8_t SENSOR_PINS[NUM_SENSORS] = {A6, A5, A4, A3, A2, A1, A0};

const bool LINE_READS_HIGH = false;

const bool SENSOR_ON[NUM_SENSORS] = {true, true, true, true, true, true, true};

const uint8_t L_PWM = 6;
const uint8_t L_DIR = 9;
const uint8_t R_PWM = 5;
const uint8_t R_DIR = 8;
const bool L_INVERT = false;
const bool R_INVERT = false;
const uint8_t DIR_FORWARD_LEVEL = LOW;

const bool DIR_INVERTS_PWM = false;

const uint8_t LED_PIN = 13;

const uint8_t TRACK = 1;   // 1 = 트랙1, 2 = 트랙2, 0 = 트랙 규칙 끔
const unsigned long CROSS_HOLD_MS = 150 * 8;

int   BASE_SPEED = 230;
float KP = 0.12;
float KD = 2.0;
const int MAX_SPEED = 255;

const float SOFT_KP_RATIO = 1.0;
const int   STRAIGHT_ERR  = 500;
const int   STRAIGHT_FULL = 1000;
const int   SOFT_ERR_IN   = 1000;
const int   SOFT_ERR_OUT  = 2000;
const bool KEEP_DIFF = true;

const bool USE_MARKERS = true;
int   SHARP_SPEED = 60;
float SHARP_KP = 0.12;
float SHARP_KD = 0.8;
const unsigned long SHARP_TIMEOUT_MS = 300;

const unsigned long BRAKE_MS = 0;
const int BRAKE_SPEED = 120;
const unsigned long RAMP_MS = 300;

const int SPIN_SPEED = 130;
const int SEARCH_OUTER = 160;
const float SEARCH_K0 = 0.3, SEARCH_K1 = 0.0, SEARCH_K2 = -0.5;
const unsigned long SEARCH_T1 = 50 * 8, SEARCH_T2 = 150 * 8;
const int SEARCH_SKIP_ERR = 2000;
const unsigned long LOST_HOLD_MS = 5 * 8;
const uint8_t CROSS_MIN_WIDTH = 5;
const unsigned long SPIN_STOP_MS = 12000;

const bool ARC_AFTER_MARKER = true;
const int  ARC_OUTER = 120;
const int  ARC_INNER = 20;

const unsigned long ARC_STOP_MS = 8000;
const int SIDE_TRUST_ERR = 1500;

const int DARK_TH = 500;
const uint8_t LINE_MAX_WIDTH = 2;

const uint8_t MARKER_MIN_LOOPS = 3;
const uint8_t MARKER_CONFIRM_LOOPS = 5;

const unsigned long CROSS_IGNORE_MS = 150;

const int TURN_START_ERR = 1500;
const int TURN_END_ERR = 500;
const uint8_t TURN_END_LOOPS = 5;

const unsigned long LOOP_US = 2000;
const uint8_t TIME_SCALE = 8;
const unsigned int  DEAD_TIME_US = 100;
const unsigned long START_RAMP_MS = 1000;

const int MAX_REVERSE = 100;

const int MAX_STEP = 15;

const bool CALIBRATE_BY_HAND = true;

const int  CAL_SPEED = 90;
const bool MOTORS_ON   = true;
const bool DEBUG_PRINT = false;

enum StartMode : uint8_t { START_PAPER, START_AUTO };
const StartMode START_MODE = START_AUTO;
enum PaperColor : uint8_t { PAPER_WHITE, PAPER_BLACK };
const PaperColor PAPER_COLOR = PAPER_WHITE;

const unsigned long PAPER_ARM_MS   = 500;
const unsigned long PAPER_LINE_MS  = 20;
const unsigned long AUTO_DELAY_MS  = 1500;
const unsigned long OTHER_RESET_MS = 300;
const int     START_DARK_TH  = 500;
const uint8_t START_LINE_MAX = 3;
const uint16_t DEFAULT_CAL_MIN = 200;
const uint16_t DEFAULT_CAL_MAX = 1000;
enum Look : uint8_t { SEE_WHITE, SEE_LINE, SEE_DARK, SEE_OTHER };

const bool CODE_CAL_READY = true;
const uint16_t CODE_CAL_MIN[NUM_SENSORS] = {32, 205, 222, 269, 242, 241, 183};
const uint16_t CODE_CAL_MAX[NUM_SENSORS] = {105, 302, 317, 320, 318, 317, 305};

const bool  START_SCALE_ON  = true;
const float START_SCALE_MIN = 0.70;
const float START_SCALE_MAX = 1.30;
const int   START_WHITE_MAX = 300;

enum Mode : uint8_t { M_NORMAL, M_ARMED, M_SPIN };

struct Seen {
  bool   found;
  int    pos;
  int8_t ext;
};

const int CENTER = (NUM_SENSORS - 1) * 1000 / 2;

uint16_t calMin[NUM_SENSORS], calMax[NUM_SENSORS];
int  sensorVal[NUM_SENSORS];
int  lastPos = CENTER;
int  lastError = 0;

const uint8_t D_SPAN_LOOPS = 16;
int  errHist[D_SPAN_LOOPS];
uint8_t errIdx = 0;
void resetD(int e) {
  for (uint8_t i = 0; i < D_SPAN_LOOPS; i++) errHist[i] = e;
  lastError = e;
}
int8_t lDirState = -1, rDirState = -1;
int  lastLeft = 0, lastRight = 0;

Mode mode = M_NORMAL;
int8_t turnDir = 0;
int8_t spinDir = 1;
bool spinArc = false;
unsigned long armTime = 0, spinStart = 0, rampStart = 0;
bool rampActive = false;
unsigned long runStart = 0;
bool startRampOn = false;
bool turnStarted = false;
uint8_t endLoops = 0;

int8_t  evSide = 0;
uint8_t evLoops = 0;
int     evStartPos = CENTER;
bool    evIsCorner = false;
int     goodPos = CENTER;
unsigned long crossUntil = 0;
unsigned long crossHoldUntil = 0;
int8_t  pendSide = 0;
uint8_t pendLoops = 0;

void driveOne(uint8_t pwmPin, uint8_t dirPin, int speed, bool invert, int8_t &dirState) {
  if (!MOTORS_ON) speed = 0;
  if (invert) speed = -speed;
  speed = constrain(speed, -MAX_SPEED, MAX_SPEED);

  int8_t dir = (speed >= 0) ? 1 : 0;
  if (dir != dirState) {
    analogWrite(pwmPin, 0);
    delayMicroseconds(DEAD_TIME_US);
    digitalWrite(dirPin, dir ? DIR_FORWARD_LEVEL : !DIR_FORWARD_LEVEL);
    dirState = dir;
  }
  int duty = abs(speed);
  bool dirHigh = dir ? (DIR_FORWARD_LEVEL == HIGH) : (DIR_FORWARD_LEVEL == LOW);
  if (DIR_INVERTS_PWM && dirHigh) duty = 255 - duty;
  analogWrite(pwmPin, duty);
}

int prevCmdL = 0, prevCmdR = 0;

int limitCmd(int target, int &prev) {
  if (target < -MAX_REVERSE) target = -MAX_REVERSE;
  if (target == 0) { prev = 0; return 0; }
  int d = target - prev;
  if (d > MAX_STEP) d = MAX_STEP;
  else if (d < -MAX_STEP) d = -MAX_STEP;
  prev += d;
  return prev;
}

void setMotors(int left, int right) {
  left  = limitCmd(left,  prevCmdL);
  right = limitCmd(right, prevCmdR);

  if (startRampOn) {
    unsigned long t = millis() - runStart;
    if (t >= START_RAMP_MS) startRampOn = false;
    else {
      left  = (int)((long)left  * (long)t / (long)START_RAMP_MS);
      right = (int)((long)right * (long)t / (long)START_RAMP_MS);
    }
  }
  lastLeft = left; lastRight = right;
  driveOne(L_PWM, L_DIR, left,  L_INVERT, lDirState);
  driveOne(R_PWM, R_DIR, right, R_INVERT, rDirState);
}

void setMotorsPD(int left, int right) {
  if (KEEP_DIFF) {
    if (left > MAX_SPEED)        { right -= left - MAX_SPEED;   left = MAX_SPEED; }
    else if (left < -MAX_SPEED)  { right += -MAX_SPEED - left;  left = -MAX_SPEED; }
    if (right > MAX_SPEED)       { left -= right - MAX_SPEED;   right = MAX_SPEED; }
    else if (right < -MAX_SPEED) { left += -MAX_SPEED - right;  right = -MAX_SPEED; }
  }
  setMotors(left, right);
}

void drivePD(int pos, int base, float kp, float kd) {
  int error = pos - CENTER;
  int oldError = errHist[errIdx];
  errHist[errIdx] = error;
  errIdx = (errIdx + 1) % D_SPAN_LOOPS;

  int ae = abs(error);
  float kpUse = kp;
  if (ae <= SOFT_ERR_IN) kpUse = kp * SOFT_KP_RATIO;
  else if (ae < SOFT_ERR_OUT)
    kpUse = kp * (SOFT_KP_RATIO + (1.0 - SOFT_KP_RATIO) * (float)(ae - SOFT_ERR_IN) / (float)(SOFT_ERR_OUT - SOFT_ERR_IN));
  float pGain = 1.0;
  if (ae <= STRAIGHT_ERR) pGain = 0.0;
  else if (ae < STRAIGHT_FULL) pGain = (float)(ae - STRAIGHT_ERR) / (float)(STRAIGHT_FULL - STRAIGHT_ERR);
  float correction = pGain * kpUse * error + kd * (error - oldError);
  lastError = error;
  setMotorsPD(base + (int)correction, base - (int)correction);
}

void readSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (!SENSOR_ON[i]) { sensorVal[i] = 0; continue; }
    int raw = analogRead(SENSOR_PINS[i]);
    int range = (int)calMax[i] - (int)calMin[i];
    long v = 0;
    if (range > 0) v = (long)(raw - (int)calMin[i]) * 1000 / range;
    v = constrain(v, 0, 1000);
    if (!LINE_READS_HIGH) v = 1000 - v;
    sensorVal[i] = (int)v;
  }

  for (uint8_t i = 1; i + 1 < NUM_SENSORS; i++)
    if (!SENSOR_ON[i] && SENSOR_ON[i - 1] && SENSOR_ON[i + 1])
      sensorVal[i] = (sensorVal[i - 1] + sensorVal[i + 1]) / 2;
}

int weightedPos(int8_t from, int8_t to) {
  if (from < 0) from = 0;
  if (to > (int8_t)NUM_SENSORS - 1) to = NUM_SENSORS - 1;
  long weighted = 0, sum = 0;
  for (int8_t i = from; i <= to; i++) {
    int v = sensorVal[i];
    if (v > 50) { weighted += (long)v * i * 1000; sum += v; }
  }
  if (sum == 0) return lastPos;
  return (int)(weighted / sum);
}

Seen analyze() {
  Seen s;
  s.found = false; s.pos = lastPos; s.ext = 0;
  readSensors();

  int8_t ref = (lastPos + 500) / 1000;
  int8_t bestA = -1, bestB = -1, bestDist = 127;
  int8_t i = 0;
  while (i < (int8_t)NUM_SENSORS) {
    if (sensorVal[i] > DARK_TH) {
      int8_t a = i;
      while (i < (int8_t)NUM_SENSORS && sensorVal[i] > DARK_TH) i++;
      int8_t b = i - 1;
      int8_t dist = (ref < a) ? (a - ref) : (ref > b) ? (ref - b) : 0;
      if (dist < bestDist) { bestDist = dist; bestA = a; bestB = b; }
    } else {
      i++;
    }
  }
  if (bestA < 0) return s;

  s.found = true;
  int8_t width = bestB - bestA + 1;
  if (TRACK == 1 && width >= (int8_t)CROSS_MIN_WIDTH) {
    s.ext = 2;
    s.pos = lastPos;
  } else if (width <= (int8_t)LINE_MAX_WIDTH) {
    s.pos = weightedPos(bestA - 1, bestB + 1);
  } else {
    int8_t leftExtra  = ref - bestA;
    int8_t rightExtra = bestB - ref;
    if ((bestA == 0 && bestB == (int8_t)NUM_SENSORS - 1) ||
        (leftExtra >= (int8_t)LINE_MAX_WIDTH && rightExtra >= (int8_t)LINE_MAX_WIDTH)) {
      if (TRACK == 2) {
        s.pos = weightedPos(bestA - 1, bestB + 1);
      } else {
        s.ext = 2;
        s.pos = lastPos;
      }
    } else if (rightExtra > leftExtra) {
      s.ext = 1;
      s.pos = weightedPos(bestA - 1, bestA + LINE_MAX_WIDTH - 1);
    } else if (leftExtra > rightExtra) {
      s.ext = -1;
      s.pos = weightedPos(bestB - LINE_MAX_WIDTH + 1, bestB + 1);
    } else {
      s.pos = weightedPos(bestA - 1, bestB + 1);
    }
  }

  unsigned long ms = millis();
  if (s.ext == 2) { crossUntil = ms + CROSS_IGNORE_MS; crossHoldUntil = ms + CROSS_HOLD_MS; }

  uint8_t darkCount = 0;
  for (uint8_t j = 0; j < NUM_SENSORS; j++) if (sensorVal[j] > DARK_TH) darkCount++;
  if (s.ext == 0) { if (darkCount == width) goodPos = s.pos; }

  else if (s.ext == 2 || (long)(crossUntil - ms) > 0 || abs(s.pos - goodPos) > 1000) s.pos = goodPos;
  lastPos = s.pos;
  return s;
}

void logEvent(const __FlashStringHelper *msg, int8_t dir) {
  if (!DEBUG_PRINT) return;
  Serial.print(millis() / TIME_SCALE); Serial.print(F(" ms  "));
  Serial.print(msg);
  if (dir > 0) Serial.println(F(" (오른쪽)"));
  else if (dir < 0) Serial.println(F(" (왼쪽)"));
  else Serial.println();
}

void updateLed() {
  if (LED_PIN != 255) digitalWrite(LED_PIN, mode == M_NORMAL ? LOW : HIGH);
}

void arm(int8_t dir, unsigned long ms) {
  mode = M_ARMED;
  turnDir = dir;
  armTime = ms;
  turnStarted = false;
  endLoops = 0;
  logEvent(F("[예고] 곧 급커브"), dir);
  updateLed();
}

void startSpin(int8_t dir, unsigned long ms, bool arc) {
  mode = M_SPIN;
  spinDir = dir;
  spinArc = arc;
  spinStart = ms;
  if (!arc && abs(lastPos - CENTER) > SEARCH_SKIP_ERR) spinStart = ms - SEARCH_T1;
  if (arc) logEvent(F("[회전] 마커 뒤 선 잃음, 곡선으로 돎"), dir);
  else     logEvent(F("[회전] 선 잃음, 제자리 회전"), dir);
  updateLed();
}

void spinMotors() {
  if (spinArc) {
    if (spinDir > 0) setMotors(ARC_OUTER, ARC_INNER);
    else             setMotors(ARC_INNER, ARC_OUTER);
  } else {
    unsigned long t = millis() - spinStart;
    float k;
    if (t < SEARCH_T1)      k = SEARCH_K0 + (SEARCH_K1 - SEARCH_K0) * (float)t / (float)SEARCH_T1;
    else if (t < SEARCH_T2) k = SEARCH_K1 + (SEARCH_K2 - SEARCH_K1) * (float)(t - SEARCH_T1) / (float)(SEARCH_T2 - SEARCH_T1);
    else                    k = SEARCH_K2;
    int inner = (int)(SEARCH_OUTER * k);
    if (spinDir > 0) setMotors(SEARCH_OUTER, inner);
    else             setMotors(inner, SEARCH_OUTER);
  }
}

void backToNormal(unsigned long ms, const __FlashStringHelper *why) {
  mode = M_NORMAL;
  rampStart = ms;
  rampActive = true;
  logEvent(why, 0);
  updateLed();
}

int currentBaseSpeed(unsigned long ms) {
  if (!rampActive) return BASE_SPEED;
  unsigned long t = ms - rampStart;
  if (t >= RAMP_MS) { rampActive = false; return BASE_SPEED; }
  return SHARP_SPEED + (int)((long)(BASE_SPEED - SHARP_SPEED) * (long)t / (long)RAMP_MS);
}

void calibrate() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = 1023; calMax[i] = 0; }

  unsigned long t0 = millis();
  const unsigned long dur = 3000;
  while (millis() - t0 < dur) {
    if (!CALIBRATE_BY_HAND) {

      unsigned long t = millis() - t0;
      uint8_t phase = (t / 188) % 4;
      int sp = (phase == 0 || phase == 3) ? CAL_SPEED : -CAL_SPEED;
      setMotors(sp, -sp);
    }
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      uint16_t raw = analogRead(SENSOR_PINS[i]);
      if (raw < calMin[i]) calMin[i] = raw;
      if (raw > calMax[i]) calMax[i] = raw;
    }
  }
  setMotors(0, 0);

  Serial.println(F("보정 결과 (min / max):"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(i); Serial.print(F(": "));
    Serial.print(calMin[i]); Serial.print(F(" / ")); Serial.print(calMax[i]);
    if (calMax[i] - calMin[i] < 100) Serial.print(F("   <- 차이가 너무 작아요! 센서/높이 확인"));
    Serial.println();
  }
}

const uint16_t CAL_MAGIC = 0xCA1B;
struct CalData { uint16_t magic; uint8_t n; uint16_t mn[NUM_SENSORS]; uint16_t mx[NUM_SENSORS]; };

void printCal() {
  Serial.println(F("지금 보정값 (min / max):"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(i); Serial.print(F(": "));
    Serial.print(calMin[i]); Serial.print(F(" / ")); Serial.println(calMax[i]);
  }
}

void saveCal() {
  CalData d;
  d.magic = CAL_MAGIC;
  d.n = NUM_SENSORS;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { d.mn[i] = calMin[i]; d.mx[i] = calMax[i]; }
  EEPROM.put(0, d);
  Serial.println(F("보정값을 EEPROM에 저장했어요 (전원을 꺼도 남아요)."));
}

bool loadCal() {
  CalData d;
  EEPROM.get(0, d);
  if (d.magic != CAL_MAGIC || d.n != NUM_SENSORS) return false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) if (SENSOR_ON[i] && d.mx[i] < d.mn[i] + 50) return false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = d.mn[i]; calMax[i] = d.mx[i]; }
  return true;
}

bool useCodeCal() {
  if (!CODE_CAL_READY) return false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
    if (SENSOR_ON[i] && CODE_CAL_MAX[i] < CODE_CAL_MIN[i] + 50) return false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = CODE_CAL_MIN[i]; calMax[i] = CODE_CAL_MAX[i]; }
  return true;
}

void useDefaultCal() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = DEFAULT_CAL_MIN; calMax[i] = DEFAULT_CAL_MAX; }
}

uint16_t baseMin[NUM_SENSORS], baseMax[NUM_SENSORS];
float startScale = 1.0;

void saveBase() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { baseMin[i] = calMin[i]; baseMax[i] = calMax[i]; }
}

void applyStartScale() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = baseMin[i]; calMax[i] = baseMax[i]; }
  startScale = 1.0;
  if (!START_SCALE_ON) return;

  long sum[NUM_SENSORS];
  for (uint8_t i = 0; i < NUM_SENSORS; i++) sum[i] = 0;
  for (uint8_t k = 0; k < 8; k++) {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) sum[i] += analogRead(SENSOR_PINS[i]);
    delay(2);
  }
  float r[NUM_SENSORS];
  uint8_t n = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (!SENSOR_ON[i]) continue;
    int avg = sum[i] / 8;
    int range = (int)baseMax[i] - (int)baseMin[i];
    if (range <= 0 || baseMax[i] == 0) continue;
    long v = (long)(avg - (int)baseMin[i]) * 1000 / range;
    v = constrain(v, 0, 1000);
    long darkness = LINE_READS_HIGH ? v : 1000 - v;
    if (darkness < START_WHITE_MAX) r[n++] = (float)avg / (float)baseMax[i];
  }
  if (n < 2) {
    Serial.println(F("[출발 보정] 흰 바닥을 보는 센서가 2개 미만이라 고정값 그대로"));
    return;
  }

  for (uint8_t a = 0; a < n; a++)
    for (uint8_t b = a + 1; b < n; b++)
      if (r[b] < r[a]) { float t = r[a]; r[a] = r[b]; r[b] = t; }
  float s = (n % 2) ? r[n / 2] : (r[n / 2 - 1] + r[n / 2]) / 2.0;
  s = constrain(s, START_SCALE_MIN, START_SCALE_MAX);
  startScale = s;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    calMin[i] = (uint16_t)constrain((long)(baseMin[i] * s + 0.5), 0L, 1023L);
    calMax[i] = (uint16_t)constrain((long)(baseMax[i] * s + 0.5), 0L, 1023L);
  }
  Serial.print(F("[출발 보정] 흰색 비율 ")); Serial.print(s, 2);
  Serial.print(F(" (흰 센서 ")); Serial.print(n); Serial.println(F("개 기준) -> 이번 주행만 적용"));
}

bool started = false;
bool gateArmed = false;
unsigned long paperSince = 0, lineSince = 0, otherSince = 0;
unsigned long lastBlink = 0;
bool blinkOn = false;

Look look() {
  uint8_t dark = 0;
  int8_t first = -1, last = -1;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (sensorVal[i] > START_DARK_TH) { dark++; if (first < 0) first = i; last = i; }
  }
  if (dark == 0) return SEE_WHITE;
  if (dark == NUM_SENSORS) return SEE_DARK;
  if (dark <= START_LINE_MAX && (uint8_t)(last - first + 1) == dark) return SEE_LINE;
  return SEE_OTHER;
}

void gateReset() { gateArmed = false; paperSince = lineSince = otherSince = 0; }

void gateOther(unsigned long ms) {
  paperSince = 0;
  if (!otherSince) otherSince = ms;
  if (ms - otherSince >= OTHER_RESET_MS && (gateArmed || lineSince)) {
    Serial.println(START_MODE == START_PAPER ? F("[대기] 준비 취소 -> 다시 종이 위에 올려 주세요")
                                             : F("[대기] 카운트다운 취소 (선이 안 보이거나 들어올림)"));
    gateReset();
  }
}

bool gateUpdate(unsigned long ms) {
  Look k = look();
  if (START_MODE == START_PAPER) {
    Look paper = (PAPER_COLOR == PAPER_WHITE) ? SEE_WHITE : SEE_DARK;
    if (k == paper) {
      otherSince = 0; lineSince = 0;
      if (!paperSince) paperSince = ms;
      if (!gateArmed && ms - paperSince >= PAPER_ARM_MS) {
        gateArmed = true;
        Serial.println(F("[대기] 종이 확인 -> 준비 완료. 종이를 빼면 출발해요"));
      }
      return false;
    }
    if (k == SEE_LINE && gateArmed) {
      otherSince = 0; paperSince = 0;
      if (!lineSince) lineSince = ms;
      return ms - lineSince >= PAPER_LINE_MS;
    }
    lineSince = 0;
    gateOther(ms);
    return false;
  }

  if (k == SEE_LINE) {
    otherSince = 0;
    if (!lineSince) {
      lineSince = ms;
      gateArmed = true;
      Serial.print(F("[대기] 선 확인 -> "));
      Serial.print(AUTO_DELAY_MS / (1000.0 * TIME_SCALE), 2);
      Serial.println(F("초 뒤 출발 (손 떼세요)"));
    }
    return ms - lineSince >= AUTO_DELAY_MS;
  }
  gateOther(ms);
  return false;
}

void gateLed(unsigned long ms) {
  if (LED_PIN == 255) return;
  unsigned long period = gateArmed ? 100 : 500;
  if (ms - lastBlink >= period) { lastBlink = ms; blinkOn = !blinkOn; digitalWrite(LED_PIN, blinkOn ? HIGH : LOW); }
}

void printLook() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { Serial.print(sensorVal[i]); Serial.print('\t'); }
  Look k = look();
  if (k == SEE_WHITE)     Serial.println(F("-> 전부 흰색"));
  else if (k == SEE_LINE) Serial.println(F("-> 선"));
  else if (k == SEE_DARK) Serial.println(F("-> 전부 검정"));
  else                    Serial.println(F("-> 그 밖"));
}

void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') {
      Serial.println(CALIBRATE_BY_HAND ? F("[보정] 1초 뒤 시작. 3초 동안 로봇을 손으로 선 위로 좌우로 밀어 주세요")
                                       : F("[보정] 1초 뒤 3초 동안 제자리에서 좌우로 돌아요. 선 가운데에 올려 두세요"));
      delay(1000);
      calibrate();
      saveCal();
      saveBase();
      if (CODE_CAL_READY) Serial.println(F("  (지금은 이 값으로 달려요. 다만 다시 켜면 코드(2-7)에 넣은 값을 써요)"));
      gateReset();
    } else if (c == 'p') {
      printCal();
    } else if (c == 's') {
      readSensors();
      printLook();
    }
  }
}

void beginRun() {
  applyStartScale();
  readSensors();
  lastPos = weightedPos(0, NUM_SENSORS - 1);
  goodPos = lastPos;
  resetD(0);
  mode = M_NORMAL;
  rampActive = false;
  evSide = 0; evLoops = 0; evIsCorner = false;
  pendSide = 0; pendLoops = 0;
  crossUntil = 0;
  gateReset();
  started = true;
  runStart = millis();
  startRampOn = (START_RAMP_MS > 0);
  updateLed();
  Serial.println(F("출발!"));
}

void endRun(const __FlashStringHelper *why) {
  startRampOn = false;
  setMotors(0, 0);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = baseMin[i]; calMax[i] = baseMax[i]; }
  started = false;
  gateReset();
  Serial.println(why);
}

void setup() {

  TCCR0B = (TCCR0B & 0xF8) | 0x02;

  ADCSRA = (ADCSRA & 0xF8) | 0x04;
  pinMode(L_PWM, OUTPUT); pinMode(L_DIR, OUTPUT);
  pinMode(R_PWM, OUTPUT); pinMode(R_DIR, OUTPUT);
  analogWrite(L_PWM, 0);  analogWrite(R_PWM, 0);
  setMotors(0, 0);
  if (LED_PIN != 255) pinMode(LED_PIN, OUTPUT);

  Serial.begin(57600);
  Serial.println(F("라인트레이서(마커 버전). 모터는 출발 신호 전까지 안 돌아요."));
  if (useCodeCal()) {
    Serial.println(F("코드(2-7)에 넣은 보정값을 써요."));
  } else if (loadCal()) {
    if (CODE_CAL_READY) Serial.println(F("!! 코드(2-7) 보정값에 차이 50 미만인 센서가 있어서 대신 EEPROM 값을 써요."));
    Serial.println(F("저장된 보정값(EEPROM)을 불러왔어요."));
  } else {
    useDefaultCal();
    Serial.println(F("!! 저장된 보정값이 없어서 기본값을 써요. 트랙 위에서 'c'로 보정하세요."));
  }
  printCal();
  saveBase();
  if (START_MODE == START_PAPER) Serial.println(F("출발: 종이 위에 올려 두고, 종이를 빼면 출발"));
  else { Serial.print(F("출발: 선 위에 가만히 두면 ")); Serial.print(AUTO_DELAY_MS / (1000.0 * TIME_SCALE), 2); Serial.println(F("초 뒤 출발")); }
  Serial.println(F("명령: c = 보정해서 저장, p = 보정값 보기, s = 센서 보기"));
  started = false;
  gateReset();
}

void loop() {
  static unsigned long lastLoop = 0;
  unsigned long now = micros();
  if (now - lastLoop < LOOP_US) return;
  lastLoop = now;
  unsigned long ms = millis();

  if (!started) {
    setMotors(0, 0);
    handleSerial();
    readSensors();
    gateLed(ms);
    if (gateUpdate(ms)) beginRun();
    return;
  }

  Seen s = analyze();

  int8_t markerSide = 0;
  int8_t cornerHint = 0;

  if (pendSide != 0) {
    if (!s.found) {
      cornerHint = pendSide;
      pendSide = 0;
    } else if (s.ext == 0) {
      if (++pendLoops >= MARKER_CONFIRM_LOOPS) {
        markerSide = pendSide;
        pendSide = 0;
        logEvent(F("마커 확인"), markerSide);
      }
    } else {
      pendSide = 0;
    }
  }
  if ((long)(crossUntil - ms) > 0 || (TRACK == 1 && (long)(crossHoldUntil - ms) > 0)) {
    evSide = 0; evLoops = 0; evIsCorner = false;
  } else if (s.found && (s.ext == -1 || s.ext == 1)) {
    if (evSide == s.ext) {
      if (evLoops < 255) evLoops++;
    } else {
      evSide = s.ext;
      evLoops = 1;
      evStartPos = s.pos;

      evIsCorner = (mode == M_ARMED && s.ext == turnDir);
    }
  } else if (evSide != 0) {
    if (!s.found) {
      cornerHint = evSide;
    } else if (!evIsCorner && s.ext == 0 && evLoops >= MARKER_MIN_LOOPS &&
               abs(s.pos - evStartPos) <= 1000) {
      if (MARKER_CONFIRM_LOOPS > 0) {
        pendSide = evSide;
        pendLoops = 0;
      } else {
        markerSide = evSide;
        logEvent(F("마커 확인"), markerSide);
      }
    }
    evSide = 0;
    evLoops = 0;
    evIsCorner = false;
  }

  if (TRACK == 1) {
    if (markerSide < 0) markerSide = 0;
    if (cornerHint > 0) cornerHint = 0;
  }
  bool crossHold = (TRACK == 1) && ((long)(crossHoldUntil - ms) > 0);
  static bool lostOn = false;
  static unsigned long lostStart = 0;
  static int8_t lostHint = 0;
  if (s.found) lostOn = false;
  else if (!lostOn) { lostOn = true; lostStart = ms; lostHint = cornerHint; }
  bool lostShort = lostOn && (ms - lostStart < LOST_HOLD_MS);

  switch (mode) {

    case M_NORMAL: {
      if (!s.found && crossHold) { int b = currentBaseSpeed(ms); setMotors(b, b); break; }
      if (!s.found && lostShort) { drivePD(lastPos, currentBaseSpeed(ms), KP, KD); break; }
      if (!s.found) {
        int8_t dir = lostHint != 0 ? lostHint : (lastPos >= CENTER ? 1 : -1);
        startSpin(dir, ms, false);
        spinMotors();
        break;
      }
      if (TRACK == 1 && (s.ext == 2 || (crossHold && s.ext != 0))) { int b = currentBaseSpeed(ms); setMotors(b, b); break; }
      if (USE_MARKERS && markerSide != 0) {
        arm(-markerSide, ms);
        drivePD(s.pos, SHARP_SPEED, SHARP_KP, SHARP_KD);
        break;
      }
      drivePD(s.pos, currentBaseSpeed(ms), KP, KD);
      break;
    }

    case M_ARMED: {
      if (!s.found && crossHold) { setMotors(SHARP_SPEED, SHARP_SPEED); break; }
      if (!s.found && lostShort) { drivePD(lastPos, SHARP_SPEED, SHARP_KP, SHARP_KD); break; }
      if (!s.found) {

        int8_t dir = turnDir;
        int lastErr = lastPos - CENTER;
        if (lostHint != 0) dir = lostHint;
        else if (lastErr >  SIDE_TRUST_ERR) dir = 1;
        else if (lastErr < -SIDE_TRUST_ERR) dir = -1;
        startSpin(dir, ms, ARC_AFTER_MARKER);
        spinMotors();
        break;
      }
      if (markerSide != 0) {
        arm(-markerSide, ms);
      }

      int err = s.pos - CENTER;

      if (turnDir * err > TURN_START_ERR || s.ext == turnDir) turnStarted = true;

      if (turnStarted && abs(err) < TURN_END_ERR) {
        if (endLoops < 255) endLoops++;
      } else {
        endLoops = 0;
      }

      if (endLoops >= TURN_END_LOOPS) {
        backToNormal(ms, F("[일반] 커브 완료"));
        drivePD(s.pos, currentBaseSpeed(ms), KP, KD);
        break;
      }
      if (ms - armTime > SHARP_TIMEOUT_MS) {
        backToNormal(ms, F("[일반] 예고 시간 초과"));
        drivePD(s.pos, currentBaseSpeed(ms), KP, KD);
        break;
      }

      if (BRAKE_MS > 0 && ms - armTime < BRAKE_MS) {
        setMotors(-BRAKE_SPEED, -BRAKE_SPEED);
        resetD(err);
      } else {
        drivePD(s.pos, SHARP_SPEED, SHARP_KP, SHARP_KD);
      }
      break;
    }

    case M_SPIN: {
      if (s.found) {
        resetD(s.pos - CENTER);
        bool wasArc = spinArc;
        backToNormal(ms, F("[일반] 선 다시 찾음"));
        if (!wasArc) rampActive = false;
        drivePD(s.pos, currentBaseSpeed(ms), KP, KD);
        break;
      }
      if (ms - spinStart > (spinArc ? ARC_STOP_MS : SPIN_STOP_MS)) {
        endRun(F("[정지] 선을 못 찾음 -> 다시 대기 (다시 출발하려면 출발 신호부터)"));
        return;
      }
      spinMotors();
      break;
    }
  }

  if (DEBUG_PRINT) {
    static unsigned long lastPrint = 0;
    if (ms - lastPrint > 100) {
      lastPrint = ms;
      for (uint8_t i = 0; i < NUM_SENSORS; i++) { Serial.print(sensorVal[i]); Serial.print('\t'); }
      Serial.print(F("pos=")); Serial.print(s.pos);
      Serial.print(F(" ext=")); Serial.print((int)s.ext);
      Serial.print(F(" mode="));
      if (mode == M_NORMAL)     Serial.print(F("일반"));
      else if (mode == M_ARMED) Serial.print(F("예고"));
      else                      Serial.print(F("회전"));
      Serial.print(F(" L=")); Serial.print(lastLeft);
      Serial.print(F(" R=")); Serial.println(lastRight);
    }
  }
}
