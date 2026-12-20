// 라인트레이서 — 팀 주행 코드(모터 방향 맞춘 버전) + 시리얼로 파라미터 바로 조정
// 시리얼 모니터 115200 baud, 오른쪽 아래 줄 끝을 "New Line"으로 두고 명령을 입력한 뒤 Enter
//
// 주행 로직은 linetracer_team.ino와 같다. 바뀐 점
//   1) 아래 파라미터를 업로드 없이 시리얼 명령으로 바꾼다 (예: kp 1.5)
//   2) save 로 EEPROM에 저장하면 전원을 껐다 켜도 유지된다
//   3) 방향(DIR)을 바꿀 때 PWM을 먼저 0으로 내린다 (관통 전류 방지)
//   4) x 로 정지, g 로 다시 주행
//
// 명령 (한 줄에 하나)
//   ?            지금 파라미터 전부 출력
//   kp 1.2       Kp        ki 0       Ki        kd 0.01    Kd
//   sp 60        MAX_SPEED (전진·회전 속도 기준, 기본 128)
//   fwd 2.2      전진 배율 (전진 속도 = sp × fwd × 가운데 센서 가중합)
//   rot 1.0      회전 배율 (회전 세기 = sp × rot × PID 출력)
//   max 255      바퀴 하나의 최대 PWM
//   cross 60     교차로(센서 거의 다 검정)에서 직진 PWM
//   tmin 0.15    정규화 하한(흰색 기준)   tmax 0.70   정규화 상한(검정 기준)
//   a0 1         A0 센서 사용(1) / 제외(0)
//   dir 1        조향 방향 (선을 반대로 피해 가면 -1)
//   invl 1       왼쪽 모터 회전 방향 뒤집기 (왼쪽 바퀴만 거꾸로 돌 때)
//   invr 1       오른쪽 모터 회전 방향 뒤집기 (오른쪽 바퀴만 거꾸로 돌 때)
//   swap 1       좌우 모터 채널 바꾸기 (선 반대쪽 바퀴가 빨라질 때 / 왼쪽 명령에 오른쪽 바퀴가 돌 때)
//   ow 3         양끝 센서(A0, A6)의 위치 가중치. 키우면 양끝에서 더 세게 꺾는다 (기본 3, 예: 4.5)
//   edge 0       선이 가장자리로 갈수록 조향을 더 키우는 정도 (기본 0 = 꺼짐, 예: 1.5)
//                실제 조향 = PID 출력 × (1 + edge × |오차|)
//   mt l / mt r  모터 시험: 그 바퀴만 sp 속도로 1초 전진 (주행 정지 상태에서)
//   g            주행 시작   x  정지
//   save         EEPROM에 저장   load  저장값 불러오기   reset  기본값으로
//   p  PWM 출력   i  P,I,D 출력   s  정규화 센서 7개   S  원시 센서 7개

#include <EEPROM.h>

struct Params {
  uint16_t magic;
  float Kp, Ki, Kd;
  float maxSpeed, fwdGain, rotGain;
  int maxPwm, crossPwm;
  float tmin, tmax;
  int useA0;
  float steerDir;
  int invL, invR, swapLR;
  float outerW, edgeGain;
};

const uint16_t MAGIC = 0x4C56;  // 구조가 바뀌면 번호를 바꿔서 옛 저장값을 무시
Params P0;                      // 지금 쓰는 값

void setDefaults() {
  P0.magic = MAGIC;
  P0.Kp = 1.0;
  P0.Ki = 0.0;
  P0.Kd = 0.0001;
  P0.maxSpeed = 128;
  P0.fwdGain = 2.2;
  P0.rotGain = 1.0;
  P0.maxPwm = 255;
  P0.crossPwm = 60;
  P0.tmin = 0.15;
  P0.tmax = 0.70;
  P0.useA0 = 1;
  P0.steerDir = 1.0;
  P0.invL = 0;
  P0.invR = 0;
  P0.swapLR = 0;
  P0.outerW = 3.0;
  P0.edgeGain = 0.0;
}

void driveLR(int l, int r);   // 아래에 정의

bool running = true;

float P = 0;
float I = 0;
float D = 0;
float dt = 0.001;
float prev_error = 0;
const float MAX_I = 0.5;
unsigned long micro = 0;

int lastDirL = -1, lastDirR = -1;
int PWM_L = 0, PWM_R = 0;
float IR[7] = {0};

char lineBuf[24];
uint8_t lineLen = 0;

void printParams() {
  Serial.print(F("kp ")); Serial.print(P0.Kp, 4);
  Serial.print(F("  ki ")); Serial.print(P0.Ki, 4);
  Serial.print(F("  kd ")); Serial.println(P0.Kd, 5);
  Serial.print(F("sp ")); Serial.print(P0.maxSpeed, 1);
  Serial.print(F("  fwd ")); Serial.print(P0.fwdGain, 2);
  Serial.print(F("  rot ")); Serial.print(P0.rotGain, 2);
  Serial.print(F("  max ")); Serial.print(P0.maxPwm);
  Serial.print(F("  cross ")); Serial.println(P0.crossPwm);
  Serial.print(F("tmin ")); Serial.print(P0.tmin, 3);
  Serial.print(F("  tmax ")); Serial.print(P0.tmax, 3);
  Serial.print(F("  a0 ")); Serial.print(P0.useA0);
  Serial.print(F("  dir ")); Serial.print(P0.steerDir, 0);
  Serial.print(F("  invl ")); Serial.print(P0.invL);
  Serial.print(F("  invr ")); Serial.print(P0.invR);
  Serial.print(F("  swap ")); Serial.print(P0.swapLR);
  Serial.print(F("  ow ")); Serial.print(P0.outerW, 2);
  Serial.print(F("  edge ")); Serial.print(P0.edgeGain, 2);
  if (running) Serial.println(F("  [주행중]"));
  else Serial.println(F("  [정지]"));
}

void stopAll() {
  analogWrite(5, 0);
  analogWrite(6, 0);
  PWM_L = 0;
  PWM_R = 0;
}

// 명령 한 줄 처리
void handleLine(char *s) {
  while (*s == ' ') s++;
  if (*s == 0) return;

  char *val = s;
  while (*val && *val != ' ') val++;
  bool hasVal = false;
  if (*val == ' ') {
    *val = 0;
    val++;
    while (*val == ' ') val++;
    hasVal = (*val != 0);
  }
  float v = hasVal ? atof(val) : 0;

  // 글자 하나짜리 명령
  if (s[1] == 0) {
    char c = s[0];
    if (c == '?') { printParams(); return; }
    if (c == 'g') { running = true; I = 0; prev_error = 0; Serial.println(F("주행 시작")); return; }
    if (c == 'x') { running = false; stopAll(); Serial.println(F("정지")); return; }
    if (c == 'p') { Serial.print(PWM_L); Serial.print(F(", ")); Serial.println(PWM_R); return; }
    if (c == 'i') { Serial.print(P, 3); Serial.print(F(", ")); Serial.print(I, 3); Serial.print(F(", ")); Serial.println(D, 3); return; }
    if (c == 's') {
      for (int k = 0; k < 7; k++) { Serial.print(IR[k], 2); if (k < 6) Serial.print(F(", ")); }
      Serial.println();
      return;
    }
    if (c == 'S') {
      for (int k = 0; k < 7; k++) { Serial.print(analogRead(A0 + k)); if (k < 6) Serial.print(F(", ")); }
      Serial.println();
      return;
    }
  }

  if (strcmp(s, "mt") == 0) {
    if (running) { Serial.println(F("먼저 x 로 정지하세요")); return; }
    bool left = (val[0] == 'l' || val[0] == 'L');
    Serial.println(left ? F("왼쪽 바퀴 1초 전진 (앞으로 돌아야 정상)") : F("오른쪽 바퀴 1초 전진 (앞으로 돌아야 정상)"));
    int duty = constrain((int)P0.maxSpeed, 0, P0.maxPwm);
    if (left) driveLR(duty, 0); else driveLR(0, duty);
    delay(1000);
    driveLR(0, 0);
    Serial.println(F("끝"));
    return;
  }
  if (strcmp(s, "save") == 0) { EEPROM.put(0, P0); Serial.println(F("저장함")); return; }
  if (strcmp(s, "load") == 0) {
    Params t;
    EEPROM.get(0, t);
    if (t.magic == MAGIC) { P0 = t; Serial.println(F("불러옴")); }
    else Serial.println(F("저장된 값 없음"));
    printParams();
    return;
  }
  if (strcmp(s, "reset") == 0) { setDefaults(); Serial.println(F("기본값으로 되돌림 (저장하려면 save)")); printParams(); return; }

  if (!hasVal) {
    Serial.print(F("값이 없음: "));
    Serial.println(s);
    return;
  }

  if      (strcmp(s, "kp") == 0)    P0.Kp = v;
  else if (strcmp(s, "ki") == 0)    { P0.Ki = v; I = 0; }
  else if (strcmp(s, "kd") == 0)    P0.Kd = v;
  else if (strcmp(s, "sp") == 0)    P0.maxSpeed = constrain(v, 0, 255);
  else if (strcmp(s, "fwd") == 0)   P0.fwdGain = v;
  else if (strcmp(s, "rot") == 0)   P0.rotGain = v;
  else if (strcmp(s, "max") == 0)   P0.maxPwm = constrain((int)v, 0, 255);
  else if (strcmp(s, "cross") == 0) P0.crossPwm = constrain((int)v, 0, 255);
  else if (strcmp(s, "tmin") == 0)  P0.tmin = v;
  else if (strcmp(s, "tmax") == 0)  P0.tmax = v;
  else if (strcmp(s, "a0") == 0)    P0.useA0 = (v != 0) ? 1 : 0;
  else if (strcmp(s, "dir") == 0)   P0.steerDir = (v < 0) ? -1.0 : 1.0;
  else if (strcmp(s, "invl") == 0)  P0.invL = (v != 0) ? 1 : 0;
  else if (strcmp(s, "invr") == 0)  P0.invR = (v != 0) ? 1 : 0;
  else if (strcmp(s, "swap") == 0)  P0.swapLR = (v != 0) ? 1 : 0;
  else if (strcmp(s, "ow") == 0)    P0.outerW = constrain(v, 1.0, 10.0);
  else if (strcmp(s, "edge") == 0)  P0.edgeGain = constrain(v, 0.0, 10.0);
  else {
    Serial.print(F("모르는 명령: "));
    Serial.println(s);
    return;
  }
  if (P0.tmax <= P0.tmin + 0.01) {
    P0.tmax = P0.tmin + 0.01;
    Serial.println(F("주의: tmax가 tmin보다 커야 해서 조정함"));
  }
  printParams();
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = 0;
        handleLine(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }
}

// 방향이 바뀔 때만 PWM을 먼저 끄고 DIR을 바꾼다
void setMotor(uint8_t pwmPin, uint8_t dirPin, int &lastDir, int dirVal, int duty) {
  if (dirVal != lastDir) {
    analogWrite(pwmPin, 0);
    delayMicroseconds(200);
    digitalWrite(dirPin, dirVal);
    lastDir = dirVal;
  }
  analogWrite(pwmPin, duty);
}

// 왼쪽/오른쪽 바퀴 출력 (값: -255~255, + = 전진)
// 기본: 왼쪽 DIR 8 LOW = 전진, 오른쪽 DIR 9 HIGH = 전진. invl/invr/swap 으로 바꾼다
void driveLR(int l, int r) {
  if (P0.swapLR) { int t = l; l = r; r = t; }   // 좌우 채널이 바뀌어 연결된 경우
  int fwdL = P0.invL ? HIGH : LOW;
  int fwdR = P0.invR ? LOW : HIGH;
  if (l < 0) setMotor(5, 8, lastDirL, !fwdL, -l);
  else       setMotor(5, 8, lastDirL, fwdL, l);
  if (r < 0) setMotor(6, 9, lastDirR, !fwdR, -r);
  else       setMotor(6, 9, lastDirR, fwdR, r);
}

void setup() {
  pinMode(5, OUTPUT); // PWM L PIN
  pinMode(6, OUTPUT); // PWM R PIN
  pinMode(8, OUTPUT); // DIR L PIN (LOW: 전진, HIGH: 후진)
  pinMode(9, OUTPUT); // DIR R PIN (HIGH: 전진, LOW: 후진)

  analogWrite(5, 0);
  analogWrite(6, 0);
  digitalWrite(8, LOW);
  digitalWrite(9, HIGH);
  lastDirL = LOW;
  lastDirR = HIGH;

  Serial.begin(115200);
  delay(100);
  for (int k = 0; k < 5; k++) analogRead(A0);

  setDefaults();
  Params t;
  EEPROM.get(0, t);
  if (t.magic == MAGIC) {
    P0 = t;
    Serial.println(F("EEPROM 저장값 사용"));
  } else {
    Serial.println(F("기본값 사용"));
  }
  Serial.println(F("명령: ? 파라미터, kp/ki/kd/sp/fwd/rot/max/cross/tmin/tmax/a0/dir 값, g 주행, x 정지, save 저장"));
  printParams();
}

void loop() {
  if (micro == 0) micro = micros();

  readSerial();

  float IR_SUM = 0;
  float IR_WEIGHTED_SUM = 0;
  float IR_CENTER_WSUM = 0;
  const float CENTER_WEIGHT[7] = {-0.25, 0, 0.25, 0.5, 0.25, 0, -0.25};

  for (int k = 0; k < 7; k++) {
    if (k == 0 && !P0.useA0) {
      IR[k] = 0;
      continue;
    }
    // normalize (white -> 0, black -> 1)
    IR[k] = (float)(1023 - analogRead(A0 + k)) / 1023;
    IR[k] = (IR[k] - P0.tmin) / (P0.tmax - P0.tmin);
    IR[k] = constrain(IR[k], 0.0, 1.0);

    IR_SUM += IR[k];
    float posW = 3 - k;                       // A0 = +3(오른쪽 끝) ... A6 = -3(왼쪽 끝)
    if (k == 0) posW = P0.outerW;
    if (k == 6) posW = -P0.outerW;
    IR_WEIGHTED_SUM += posW * IR[k];
    if (k >= 2 && k <= 4) IR_CENTER_WSUM += CENTER_WEIGHT[k] * IR[k];
  }

  float FWD_SPEED = P0.maxSpeed * P0.fwdGain * IR_CENTER_WSUM;
  float ROT_SPEED = P0.maxSpeed * P0.rotGain;
  float cross_thres = P0.useA0 ? 6.5 : 5.5;

  if (IR_SUM > cross_thres) {
    PWM_L = P0.crossPwm;
    PWM_R = P0.crossPwm;
    D = 0;
    prev_error = 0;
  } else if (IR_SUM > 0.1) {
    float dir_error = P0.steerDir * (IR_WEIGHTED_SUM / IR_SUM);
    P = dir_error / 3.0;                      // 양끝 가중치를 키우면 |P|가 1을 넘을 수 있다
    I += P * dt;
    I = constrain(I, -MAX_I, MAX_I);
    D = (P - prev_error) / dt;
    prev_error = P;
    float PID_SUM = (P0.Kp * P) + (P0.Ki * I) + (P0.Kd * D);
    PID_SUM *= (1.0 + P0.edgeGain * fabs(P));  // 가장자리일수록 더 세게
    PWM_L = (int)(FWD_SPEED + (PID_SUM * ROT_SPEED));
    PWM_R = (int)(FWD_SPEED - (PID_SUM * ROT_SPEED));
  } else {
    P = 0;
    D = 0;
    prev_error = 0;
    PWM_L = 0;
    PWM_R = 0;
  }

  PWM_L = constrain(PWM_L, -P0.maxPwm, P0.maxPwm);
  PWM_R = constrain(PWM_R, -P0.maxPwm, P0.maxPwm);

  if (running) {
    driveLR(PWM_L, PWM_R);
  } else {
    analogWrite(5, 0);
    analogWrite(6, 0);
  }

  unsigned long new_micro = micros();
  dt = (new_micro - micro) / 1000000.0;
  if (dt > 0.1) dt = 0.1;
  else if (dt < 0.000001) dt = 0.000001;
  micro = new_micro;
}
