// =====================================================================
// sensor_tune.ino  -  센서 보정(튜닝) 전용 스케치  (2026-12-20)
//
// 하는 일
//   - 모터는 절대 안 돌려요. 로봇을 "손으로" 선 위에서 좌우로 밀며 보정해요.
//   - 보정값(센서마다 가장 어두운 값/가장 밝은 값)을 EEPROM에 저장해요.
//     저장 형식이 line_tracer_marker / line_tracer_safe 와 똑같아서,
//     이걸로 저장한 뒤 주행 코드를 올리면 그 값을 그대로 불러 써요.
//   - 검정 기준(DARK_TH)을 바꿔 보며, 선 위에서 센서가 몇 개 검정으로 잡히는지 볼 수 있어요.
//
// 쓰는 법 (시리얼 모니터 57600, 줄 끝 설정은 아무거나)
//   1) 로봇을 트랙 선 위에 올려 두기
//   2) c  -> 3초 카운트다운 뒤 5초 동안 손으로 로봇을 선을 가로질러 좌우로 천천히 밀기
//            (7개 센서가 모두 한 번씩 선 위를 지나가게, 2~3번 왕복)
//   3) 결과 표에서 "문제"가 없는지 보기
//   4) v  -> 실시간 보기. 선 가운데에 두면 검정(#)이 1~2개, 위치가 3000 근처면 정상
//   5) w  -> EEPROM에 저장
//   6) 주행 코드(line_tracer_marker 등) 올리기 -> 저장된 보정값으로 시작
//
// 번호: 화면 1번 = A0 ... 7번 = A6  (12/20 사용자가 보는 순서에 맞춰 뒤집음. SHOW_REVERSED)
//
// 키
//   1~7 그 자리 하나만 보기 (나머지 핀은 아예 안 읽음 -> 빈 핀 값이 안 섞임)
//       흰 부분/선 위로 옮기면 최소·최대·차이가 계속 갱신됨    a 7개 다시 보기    z 최소·최대 초기화
//   s 1초 평균 한 줄 (높이 시험 기록용)
//   c 손 보정    w 저장    l 저장된 값 다시 불러오기    p 보정값 보기
//   k 보정값을 line_tracer_150 '2-7' 칸에 붙여 넣을 코드로 출력 (c 끝나면 자동으로도 나옴)
//   v 실시간 보기(켜기/끄기)    r 생값 보기(0~1023)    g 그래프용 출력(시리얼 플로터)
//   [ ] 검정 기준 -50 / +50    x 저장된 보정값 지우기(y로 확인)    h 도움말
// =====================================================================

#include <EEPROM.h>

// ---- 핀 (주행 코드와 같음) ----
const uint8_t NUM_SENSORS = 7;
const uint8_t SENSOR_PINS[NUM_SENSORS] = {A6, A5, A4, A3, A2, A1, A0};   // 왼쪽 -> 오른쪽
const bool LINE_READS_HIGH = false;   // 검정 약 200, 하양 약 1000
const uint8_t MOTOR_PINS[4] = {6, 9, 5, 8};   // L_PWM, L_DIR, R_PWM, R_DIR -> 전부 LOW로 고정
const uint8_t LED_PIN = 13;

// ---- 설정 ----
const unsigned long CAL_MS = 5000;     // 손 보정 시간
const unsigned long VIEW_MS = 200;     // 실시간 보기 갱신 주기 (12/20: 150 -> 200, IDE 시리얼 모니터 부담 줄이기)
const unsigned long VIEW_MAX_MS = 60000;  // 실시간 보기는 1분 지나면 저절로 멈춤 (켜 두고 잊어도 IDE가 안 멈추게)
const int WEAK_RANGE = 50;             // max-min 이보다 작으면 "문제" (주행 코드도 50 미만은 버림)
const int OK_RANGE = 150;              // 이보다 작으면 "약함" (흔들림이 작으면 약해도 쓸 수 있음)
                                       // 12/20 저항 바꾼 뒤 실측: 차이 약 90~500
const uint16_t DEFAULT_CAL_MIN = 200;
const uint16_t DEFAULT_CAL_MAX = 1000;

// ---- 저장 형식 (주행 코드와 반드시 같아야 함) ----
const uint16_t CAL_MAGIC = 0xCA1B;
struct CalData { uint16_t magic; uint8_t n; uint16_t mn[NUM_SENSORS]; uint16_t mx[NUM_SENSORS]; };

uint16_t calMin[NUM_SENSORS], calMax[NUM_SENSORS];
int raw[NUM_SENSORS];
int val[NUM_SENSORS];        // 0(바닥) ~ 1000(선 위)
int darkTh = 500;            // 주행 코드의 DARK_TH / START_DARK_TH 와 같은 뜻
bool saved = true;           // 보정 후 아직 저장 안 했으면 false

enum View : uint8_t { V_NONE, V_LIVE, V_RAW, V_PLOT };
View view = V_NONE;
unsigned long lastView = 0;
unsigned long viewSince = 0;     // 실시간 보기를 켠 시각
bool eraseAsk = false;

int8_t solo = -1;            // -1: 7자리 모두 / 0~6: 그 자리 하나만 읽고 보여 줌
int soloMin = 1023, soloMax = 0;

void printPinName(uint8_t i) { Serial.print('A'); Serial.print(SENSOR_PINS[i] - A0); }

// 화면 번호 순서 (12/20: 사용자가 보는 순서와 반대라서 뒤집음 -> 화면 1번 = A0 ... 7번 = A6)
//  ! 화면에 보이는 순서만 바꿔요. 저장되는 보정값 순서(주행 코드와 같아야 함)는 그대로예요.
const bool SHOW_REVERSED = true;
uint8_t idxAt(uint8_t k) { return SHOW_REVERSED ? NUM_SENSORS - 1 - k : k; }   // 화면 k번째 칸 -> 센서 번호(내부)
uint8_t numOf(uint8_t i) { return SHOW_REVERSED ? NUM_SENSORS - i : i + 1; }  // 센서 번호(내부) -> 화면 번호 1~7

// ---------------------------------------------------------------------
void readRaw() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (solo >= 0 && i != (uint8_t)solo) { raw[i] = 0; continue; }   // 한 자리 보기: 다른 핀은 안 읽음
    analogRead(SENSOR_PINS[i]);              // 첫 값은 버림 (채널 바꾼 직후 흔들림)
    long s = 0;
    for (uint8_t k = 0; k < 4; k++) s += analogRead(SENSOR_PINS[i]);
    raw[i] = s / 4;
  }
}

void normalize() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    int range = (int)calMax[i] - (int)calMin[i];
    long v = 0;
    if (range > 0) v = (long)(raw[i] - (int)calMin[i]) * 1000 / range;
    v = constrain(v, 0, 1000);
    if (!LINE_READS_HIGH) v = 1000 - v;
    val[i] = (int)v;
  }
}

// 선 위치: 0(맨 왼쪽) ~ 6000(맨 오른쪽), 가운데 3000. 검정이 없으면 -1
int position() {
  long w = 0, s = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (val[i] > 50) { w += (long)val[i] * i * 1000; s += val[i]; }
  }
  return s ? (int)(w / s) : -1;
}

// ---------------------------------------------------------------------
void printCal() {
  Serial.println(F("센서  min(검정)  max(흰색)  차이   판정"));
  int ranges[NUM_SENSORS];
  for (uint8_t i = 0; i < NUM_SENSORS; i++) ranges[i] = (int)calMax[i] - (int)calMin[i];
  // 가운데값(중앙값)과 비교해서 혼자 약한 센서 찾기
  int sorted[NUM_SENSORS];
  for (uint8_t i = 0; i < NUM_SENSORS; i++) sorted[i] = ranges[i];
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
    for (uint8_t j = i + 1; j < NUM_SENSORS; j++)
      if (sorted[j] < sorted[i]) { int t = sorted[i]; sorted[i] = sorted[j]; sorted[j] = t; }
  int median = sorted[NUM_SENSORS / 2];
  uint8_t bad = 0;
  for (uint8_t k = 0; k < NUM_SENSORS; k++) {
    uint8_t i = idxAt(k);
    Serial.print(F("  ")); Serial.print(numOf(i)); Serial.print('('); printPinName(i); Serial.print(')');
    Serial.print(F(" ")); printPad(calMin[i]);
    Serial.print(F("      ")); printPad(calMax[i]);
    Serial.print(F("     ")); printPad(ranges[i]);
    Serial.print(F("  "));
    if (ranges[i] < WEAK_RANGE) { Serial.print(F("문제: 선을 못 봤거나 센서 이상")); bad++; }
    else if (ranges[i] < OK_RANGE) Serial.print(F("약함: 센서 높이/방향 확인"));
    else if (ranges[i] * 2 < median) Serial.print(F("다른 센서보다 많이 약함"));
    else Serial.print(F("좋음"));
    Serial.println();
  }
  Serial.print(F("  (화면 1번 = A0 ... 7번 = A6)"));
  if (!saved) Serial.print(F("   * 아직 저장 안 함 -> w"));
  Serial.println();
  if (bad) Serial.println(F("  -> '문제' 센서가 있으면 저장하지 말고 c로 다시 해 보세요."));
}

// k: 지금 보정값을 line_tracer_150 '2-7. 코드에 넣는 보정값' 칸에 그대로 붙여 넣을 코드로 출력
//    순서는 화면 순서와 상관없이 주행 코드 SENSOR_PINS 순서 (A6, A5, A4, A3, A2, A1, A0)
void printCalCode() {
  Serial.println(F("// ---- 아래 4줄을 line_tracer_150의 '2-7' 칸에 덮어쓰기 (sensor_tune에서 출력) ----"));
  Serial.println(F("const bool CODE_CAL_READY = true;"));
  Serial.print(F("const uint16_t CODE_CAL_MIN[NUM_SENSORS] = {"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { Serial.print(calMin[i]); if (i < NUM_SENSORS - 1) Serial.print(F(", ")); }
  Serial.println(F("};   // 검정 (A6..A0)"));
  Serial.print(F("const uint16_t CODE_CAL_MAX[NUM_SENSORS] = {"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { Serial.print(calMax[i]); if (i < NUM_SENSORS - 1) Serial.print(F(", ")); }
  Serial.println(F("};   // 흰색 (A6..A0)"));
  Serial.println(F("// ---- 여기까지 ----"));
}

void printPad(int v) {   // 4칸 맞춤
  if (v < 1000) Serial.print(' ');
  if (v < 100) Serial.print(' ');
  if (v < 10) Serial.print(' ');
  Serial.print(v);
}

void calibrateByHand() {
  Serial.println(F("[보정] 로봇을 선 위에 두세요. 3초 뒤 시작해요."));
  for (int8_t s = 3; s > 0; s--) {
    Serial.print(s); Serial.println(F("..."));
    for (uint8_t k = 0; k < 10; k++) { digitalWrite(LED_PIN, k % 2); delay(100); }
  }
  Serial.println(F("[보정] 시작! 5초 동안 선을 가로질러 좌우로 천천히 밀어 주세요 (2~3번 왕복)"));
  digitalWrite(LED_PIN, HIGH);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = 1023; calMax[i] = 0; }
  unsigned long t0 = millis(), lastDot = t0;
  while (millis() - t0 < CAL_MS) {
    readRaw();
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (raw[i] < calMin[i]) calMin[i] = raw[i];
      if (raw[i] > calMax[i]) calMax[i] = raw[i];
    }
    if (millis() - lastDot >= 500) { lastDot = millis(); Serial.print('.'); }
  }
  digitalWrite(LED_PIN, LOW);
  Serial.println();
  Serial.println(F("[보정] 끝."));
  saved = false;
  printCal();
  Serial.println(F("  -> v 로 확인한 뒤, 괜찮으면 w 로 저장 (EEPROM)"));
  Serial.println(F("  -> 주행 코드에 직접 넣으려면 아래 코드를 복사 (다시 보려면 k)"));
  printCalCode();
}

void saveCal(bool force) {
  if (!force) {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      if (calMax[i] < calMin[i] + 50) {
        Serial.print(F("[저장 안 함] 자리 "));
        Serial.print(numOf(i)); Serial.print('('); printPinName(i); Serial.print(')');
        Serial.println(F(" 센서 차이가 50도 안 돼요. 주행 코드가 이 값을 버려요. c로 다시 보정하세요."));
        Serial.println(F("  (그 센서를 line_tracer_150의 SENSOR_ON에서 false로 끌 거라면 대문자 W로 강제 저장)"));
        return;
      }
    }
  }
  CalData d;
  d.magic = CAL_MAGIC;
  d.n = NUM_SENSORS;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { d.mn[i] = calMin[i]; d.mx[i] = calMax[i]; }
  EEPROM.put(0, d);
  saved = true;
  Serial.println(F("[저장] EEPROM에 저장했어요. 이제 주행 코드를 올리면 이 값을 써요."));
}

bool loadCal() {
  CalData d;
  EEPROM.get(0, d);
  if (d.magic != CAL_MAGIC || d.n != NUM_SENSORS) return false;
  // W로 강제 저장한 값도 불러와서 보여 줌 (차이가 작은 센서는 표에 '문제'로 표시됨)
  for (uint8_t i = 0; i < NUM_SENSORS; i++) if (d.mx[i] <= d.mn[i]) return false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = d.mn[i]; calMax[i] = d.mx[i]; }
  saved = true;
  return true;
}

void useDefault() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = DEFAULT_CAL_MIN; calMax[i] = DEFAULT_CAL_MAX; }
}

void eraseCal() {
  CalData d;
  EEPROM.get(0, d);
  d.magic = 0;
  EEPROM.put(0, d);
  useDefault();
  saved = true;
  Serial.println(F("[지움] 저장된 보정값을 지웠어요. 주행 코드는 기본값(200/1000)으로 시작해요."));
}

// ---------------------------------------------------------------------
// 실시간 보기 한 줄:  [ . . # # . . . ]  값들 | 검정 2개 | 위치 3420 (+420)
void printLive() {
  uint8_t dark = 0;
  Serial.print(F("[ "));
  for (uint8_t k = 0; k < NUM_SENSORS; k++) {
    uint8_t i = idxAt(k);
    char c = '.';
    if (val[i] > darkTh) { c = '#'; dark++; }
    else if (val[i] > darkTh / 2) c = '+';
    Serial.print(c); Serial.print(' ');
  }
  Serial.print(F("]  "));
  for (uint8_t k = 0; k < NUM_SENSORS; k++) { printPad(val[idxAt(k)]); Serial.print(' '); }
  Serial.print(F("| 검정 ")); Serial.print(dark); Serial.print(F("개 | "));
  int p = position();
  if (p >= 0 && SHOW_REVERSED) p = (NUM_SENSORS - 1) * 1000 - p;   // 화면 순서에 맞춰 위치도 뒤집어 보여 줌
  if (p < 0) Serial.print(F("선 없음"));
  else {
    Serial.print(F("위치 ")); Serial.print(p);
    Serial.print(F(" (")); if (p >= 3000) Serial.print('+'); Serial.print(p - 3000); Serial.print(')');
  }
  if (dark == 0) Serial.print(F("  전부 흰색"));
  else if (dark == NUM_SENSORS) Serial.print(F("  전부 검정"));
  else if (dark >= 3) Serial.print(F("  넓음(마커/가로선?)"));
  Serial.println();
}

// 한 자리 보기 한 줄:  [자리 1 = A6] 생값  512 |##########..........| 최소 498 최대 515 차이 17
void printSolo() {
  uint8_t i = (uint8_t)solo;
  int v = raw[i];
  if (v < soloMin) soloMin = v;
  if (v > soloMax) soloMax = v;
  Serial.print(F("[자리 ")); Serial.print(numOf(i)); Serial.print(F(" = ")); printPinName(i);
  Serial.print(F("] 생값 ")); printPad(v); Serial.print(F(" |"));
  uint8_t n = (uint8_t)((long)v * 20 / 1023);
  for (uint8_t k = 0; k < 20; k++) Serial.print(k < n ? '#' : '.');
  Serial.print(F("| 최소 ")); printPad(soloMin);
  Serial.print(F(" 최대 ")); printPad(soloMax);
  Serial.print(F(" 차이 ")); printPad(soloMax - soloMin);
  Serial.println();
}

void selectSolo(int8_t i) {
  solo = i;
  soloMin = 1023; soloMax = 0;
  if (solo < 0) {
    Serial.println(F("[7자리 모두 보기]"));
  } else {
    Serial.print(F("[자리 ")); Serial.print(numOf(solo)); Serial.print(F(" = ")); printPinName(solo);
    Serial.println(F(" 하나만 보기] 흰 부분 -> 선 위로 천천히 옮겨 보세요. z = 최소/최대 초기화, a = 7개 보기"));
    view = V_RAW;
    viewSince = millis();
  }
}

// s: 1초 동안 생값을 모아서 평균 / 흔들림(max-min)을 한 줄씩 (높이 시험 기록용)
uint8_t snapNo = 0;
void snapshot() {
  long sum[NUM_SENSORS];
  int mn[NUM_SENSORS], mx[NUM_SENSORS];
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { sum[i] = 0; mn[i] = 1023; mx[i] = 0; }
  const uint8_t N = 50;
  for (uint8_t k = 0; k < N; k++) {
    readRaw();
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      sum[i] += raw[i];
      if (raw[i] < mn[i]) mn[i] = raw[i];
      if (raw[i] > mx[i]) mx[i] = raw[i];
    }
    delay(20);
  }
  snapNo++;
  if (solo >= 0) {   // 한 자리 보기 중이면 그 자리만
    uint8_t i = (uint8_t)solo;
    Serial.print(F("#")); Serial.print(snapNo);
    Serial.print(F(" [자리 ")); Serial.print(numOf(i)); Serial.print(F(" = ")); printPinName(i);
    Serial.print(F("] 평균 ")); printPad(sum[i] / N);
    Serial.print(F("  흔들림 ")); printPad(mx[i] - mn[i]);
    Serial.println();
    return;
  }
  Serial.print(F("#")); Serial.print(snapNo); Serial.print(F(" 평균:   "));
  for (uint8_t k = 0; k < NUM_SENSORS; k++) { uint8_t i = idxAt(k); printPad(sum[i] / N); Serial.print(' '); }
  Serial.println();
  Serial.print(F("   흔들림: "));
  for (uint8_t k = 0; k < NUM_SENSORS; k++) { uint8_t i = idxAt(k); printPad(mx[i] - mn[i]); Serial.print(' '); }
  Serial.println();
}

void printRaw() {
  Serial.print(F("생값: "));
  for (uint8_t k = 0; k < NUM_SENSORS; k++) { printPad(raw[idxAt(k)]); Serial.print(' '); }
  Serial.println();
}

void printPlot() {   // 시리얼 플로터용 (도구 -> 시리얼 플로터)
  for (uint8_t k = 0; k < NUM_SENSORS; k++) {
    uint8_t i = idxAt(k);
    Serial.print('S'); Serial.print(numOf(i)); Serial.print(':'); Serial.print(val[i]); Serial.print(' ');
  }
  Serial.print(F("TH:")); Serial.println(darkTh);
}

void help() {
  Serial.println();
  Serial.println(F("=== 센서 튜닝 (모터는 안 돌아요) ==="));
  Serial.println(F(" c 손 보정(5초)   w 저장   l 저장값 불러오기   p 보정값 보기   k 보정값을 주행 코드용 코드로"));
  Serial.println(F(" v 실시간 보기    r 생값 보기   g 시리얼 플로터용   (다시 누르면 멈춤)"));
  Serial.println(F(" s 1초 평균 한 줄 (가만히 두고 누르기)"));
  Serial.println(F(" 1~7 그 자리 하나만 보기 (화면 1번 = A0 ... 7번 = A6)   a 7개 보기   z 최소/최대 초기화"));
  Serial.println(F(" [ ] 검정 기준 -50/+50   x 저장값 지우기   h 도움말"));
  Serial.print(F(" 지금 검정 기준 = ")); Serial.println(darkTh);
  Serial.println();
}

void toggleView(View v) {
  view = (view == v) ? V_NONE : v;
  viewSince = millis();
  if (view == V_NONE) Serial.println(F("(보기 멈춤)"));
}

void handleKey(char c) {
  if (eraseAsk) {
    eraseAsk = false;
    if (c == 'y') { eraseCal(); return; }
    Serial.println(F("(지우기 취소)"));
  }
  if (c >= '1' && c <= '7') { selectSolo(idxAt(c - '1')); return; }
  switch (c) {
    case 'a': selectSolo(-1); break;
    case 'z': soloMin = 1023; soloMax = 0; Serial.println(F("(최소/최대 초기화)")); break;
    case 'c':
      if (solo >= 0) { Serial.println(F("한 자리 보기 중에는 보정 안 해요. a 로 7개 보기로 돌아간 뒤 c")); break; }
      view = V_NONE; calibrateByHand(); break;
    case 'w': saveCal(false); break;
    case 'W': saveCal(true); break;
    case 'l':
      if (loadCal()) { Serial.println(F("[불러옴] 저장된 보정값:")); printCal(); }
      else Serial.println(F("[불러오기 실패] 저장된 보정값이 없어요."));
      break;
    case 'p': printCal(); break;
    case 'k': printCalCode(); break;
    case 's': view = V_NONE; snapshot(); break;
    case 'v': toggleView(V_LIVE); break;
    case 'r': toggleView(V_RAW); break;
    case 'g': toggleView(V_PLOT); break;
    case '[': darkTh = max(100, darkTh - 50);
              Serial.print(F("검정 기준 = ")); Serial.println(darkTh); break;
    case ']': darkTh = min(900, darkTh + 50);
              Serial.print(F("검정 기준 = ")); Serial.println(darkTh); break;
    case 'x': eraseAsk = true; Serial.println(F("저장된 보정값을 지울까요? 지우려면 y")); break;
    case 'h': help(); break;
    default: break;   // 줄바꿈 등은 무시
  }
}

// ---------------------------------------------------------------------
void setup() {
  for (uint8_t i = 0; i < 4; i++) { pinMode(MOTOR_PINS[i], OUTPUT); digitalWrite(MOTOR_PINS[i], LOW); }
  pinMode(LED_PIN, OUTPUT);
  Serial.begin(57600);   // 115200은 16MHz에서 오차(약 2%)가 커서 글자가 가끔 빠졌음 -> 57600 (12/20)
  delay(300);
  help();
  if (loadCal()) { Serial.println(F("저장된 보정값을 불러왔어요:")); printCal(); }
  else { useDefault(); Serial.println(F("저장된 보정값이 없어요 -> 기본값(200/1000) 사용 중. c로 보정하세요.")); }
}

void loop() {
  while (Serial.available()) handleKey(Serial.read());

  unsigned long ms = millis();
  if (view != V_NONE && ms - viewSince >= VIEW_MAX_MS) {
    view = V_NONE;
    Serial.println(F("(1분 지나서 보기 멈춤 - 계속 보려면 같은 키를 다시)"));
  }
  if (view != V_NONE && ms - lastView >= (view == V_PLOT ? 50 : VIEW_MS)) {
    lastView = ms;
    readRaw();
    normalize();
    if (solo >= 0 && view != V_PLOT) printSolo();   // 한 자리 보기: v, r 모두 그 자리 생값으로
    else if (solo >= 0) { Serial.print(F("RAW:")); Serial.println(raw[solo]); }
    else if (view == V_LIVE) printLive();
    else if (view == V_RAW) printRaw();
    else printPlot();
  }
}
