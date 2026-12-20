// =====================================================================
//  main1.ino (옛 이름 linetracer_final.ino)  -  현재 가장 완성된 라인트레이서 (2026-12-21)
//  7센서 흰 바닥 대비 하락 비율 판정 + 4단계 조향, 전원 켜고 1.5초 뒤 출발
//  모터: 5번 PWM + 8번 DIR (L), 6번 PWM + 9번 DIR (R), DIR LOW = 앞으로 (12/21 05:21 실차: 핀 교체를 되돌림)
//  시리얼 디버그: DEBUG_PRINT = true (115200)
//  PWM 주파수: 12/21 약 7.8 kHz로 변경 (5·6번 핀 = Timer0 분주비 64 -> 8, 16 MHz / 8 / 256 = 7812.5 Hz)
//    Timer0은 millis()/delay()도 써서 8배 빨라짐 -> 코드의 시간은 전부 msNow()/waitMs()로 보정
// =====================================================================

// ==================== 1. 방향 설정 ====================
const int STEER_DIR = 1;       // 선을 따라가지 않고 반대로 꺾이면 1 로 변경!

const int DIR_L_FWD = LOW;      // 왼쪽 바퀴가 뒤로 돌면 HIGH 로 변경
const int DIR_R_FWD = LOW;     // 오른쪽 바퀴가 뒤로 돌면 LOW 로 변경

// 모터 핀 (12/21 05:21 실차 확인: 6/9로 바꿨더니 선이 왼쪽일 때 왼바퀴가 빨라짐 -> 5번이 실제 왼바퀴)
// 선이 왼쪽에 있을 때 왼바퀴가 느려져야 정상. 반대면 L과 R 줄을 서로 바꾸기
const int PWM_L = 5, DIR_L = 8;
const int PWM_R = 6, DIR_R = 9;

// ==================== 2. 디버그 스위치 ====================
// 공중에서 선 댈 때 반응 확인하려면 true (시리얼 115200), 트랙 주행 시 false
const bool DEBUG_PRINT = false;

// ==================== 3. 조향 단계별 속도 (바닥 마찰 돌파용) ====================
const int STRAIGHT_PWM = 130;   // 중앙(A3): 직진
const int SLIGHT_FAST  = 145;   // A2/A4: 바깥쪽
const int SLIGHT_SLOW  = 20;    // A2/A4: 안쪽 (12/21 전압 상승으로 더 꺾음: 60 -> 20)
const int MID_FAST     = 155;   // A1/A5: 바깥쪽
const int MID_SLOW     = -50;   // A1/A5: 안쪽 약한 역회전 (12/21: 0 -> -50)
const int SHARP_FAST   = 155;   // A0/A6: 바깥쪽
const int SHARP_SLOW   = -120;  // A0/A6: 안쪽 역회전 (급커브 대응, 12/21: -75 -> -120)

// ==================== 4. 실측 기반 상대 보정값 (A0 ~ A6) ====================
// 각 센서의 흰 바닥 기준 비율 및 검은 선 판별 하락폭 (전압이 변해도 비율은 유지됨)
const float WHITE_SCALE[7] = {305.0, 317.0, 318.0, 320.0, 317.0, 302.0, 105.0};
const float DROP_THRES[7]  = {0.20,  0.12,  0.12,  0.08,  0.15,  0.16,  0.35};

// ==================== 5. PWM 주파수 (12/21 추가) ====================
const bool PWM_7K8 = true;          // true: 약 7.8 kHz / false: 기본 약 980 Hz
const unsigned long T0_SCALE = PWM_7K8 ? 8 : 1;   // Timer0이 빨라진 배수
unsigned long msNow() { return millis() / T0_SCALE; }      // 실제 ms
void waitMs(unsigned long ms) { delay(ms * T0_SCALE); }    // 실제 ms만큼 기다림

int lastL = 0;
int lastR = 0;
unsigned long lastSeenMs = 0;
unsigned long lastPrintMs = 0;

void setup() {
  pinMode(PWM_L, OUTPUT);
  pinMode(PWM_R, OUTPUT);
  pinMode(DIR_L, OUTPUT);
  pinMode(DIR_R, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);

  // 5·6번 핀 PWM 약 7.8 kHz: Timer0 분주비 8 (CS02:0 = 010)
  if (PWM_7K8) TCCR0B = (TCCR0B & 0b11111000) | 0b010;

  driveMotors(0, 0);
  if (DEBUG_PRINT) Serial.begin(115200);

  // 전원 ON 후 1.5초 대기 후 출발
  digitalWrite(LED_BUILTIN, HIGH);
  waitMs(1500);
  digitalWrite(LED_BUILTIN, LOW);
}

void loop() {
  float norm[7];
  float frameWhite = 0.0;

  // 1. 7개 센서 읽기 및 현재 프레임 기준 정규화
  for (int i = 0; i < 7; i++) {
    norm[i] = analogRead(A0 + i) / WHITE_SCALE[i];
    // A0~A5 중 가장 밝은 값 = 현재 전압 상태에서의 실시간 흰 바닥 기준
    if (i < 6 && norm[i] > frameWhite) {
      frameWhite = norm[i];
    }
  }

  // 로봇을 공중으로 높이 들었거나 전원 이상 시 정지
  if (frameWhite < 0.10) {
    driveMotors(0, 0);
    return;
  }

  // 2. 실시간 흰 바닥 대비 어두워진 비율(drop)로 흑백 판별
  int blackCount  = 0;
  int weightedSum = 0;
  int isBlack[7]  = {0};

  for (int i = 0; i < 7; i++) {
    float drop = 1.0 - (norm[i] / frameWhite);
    if (drop > DROP_THRES[i]) {
      isBlack[i] = 1;
      blackCount++;
      weightedSum += (3 - i); // A0:+3, A1:+2, A2:+1, A3:0, A4:-1, A5:-2, A6:-3
    }
  }

  int pwmL = 0;
  int pwmR = 0;
  float pos = 0.0;

  // 3. 조향 제어 (직진 고정 조건 제거)
  if (blackCount >= 1) {
    pos = STEER_DIR * ((float)weightedSum / blackCount);
    float absPos = fabs(pos);

    int fastSpd = STRAIGHT_PWM;
    int slowSpd = STRAIGHT_PWM;

    // 12/21: 단계 경계를 당겨서 더 일찍 세게 꺾음 (1.5 -> 1.2, 2.5 -> 2.0)
    if (absPos < 0.5) {
      fastSpd = STRAIGHT_PWM;
      slowSpd = STRAIGHT_PWM;
    } else if (absPos < 1.2) {
      fastSpd = SLIGHT_FAST;
      slowSpd = SLIGHT_SLOW;
    } else if (absPos < 2.0) {
      fastSpd = MID_FAST;
      slowSpd = MID_SLOW;
    } else {
      fastSpd = SHARP_FAST;
      slowSpd = SHARP_SLOW;
    }

    if (pos > 0.0) {
      pwmL = fastSpd;
      pwmR = slowSpd;
    } else if (pos < 0.0) {
      pwmL = slowSpd;
      pwmR = fastSpd;
    } else {
      pwmL = STRAIGHT_PWM;
      pwmR = STRAIGHT_PWM;
    }

    lastL = pwmL;
    lastR = pwmR;
    lastSeenMs = msNow();

  } else {
    // 선을 잠깐 놓치면 0.15초만 직전 조향 유지, 그 이상이면 정지
    if (msNow() - lastSeenMs < 150) {
      pwmL = lastL;
      pwmR = lastR;
    } else {
      pwmL = 0;
      pwmR = 0;
    }
  }

  driveMotors(pwmL, pwmR);

  if (DEBUG_PRINT && (msNow() - lastPrintMs >= 200)) {
    lastPrintMs = msNow();
    Serial.print("BLK:[");
    for (int i = 0; i < 7; i++) {
      Serial.print(isBlack[i]);
      if (i < 6) Serial.print(" ");
    }
    Serial.print("] pos:");
    Serial.print(pos, 1);
    Serial.print(" | PWM:");
    Serial.print(pwmL);
    Serial.print(",");
    Serial.println(pwmR);
  }

  waitMs(5);
}

void driveMotors(int pwmL, int pwmR) {
  if (pwmL >= 0) {
    digitalWrite(DIR_L, DIR_L_FWD);
    analogWrite(PWM_L, constrain(pwmL, 0, 255));
  } else {
    digitalWrite(DIR_L, !DIR_L_FWD);
    analogWrite(PWM_L, constrain(-pwmL, 0, 255));
  }

  if (pwmR >= 0) {
    digitalWrite(DIR_R, DIR_R_FWD);
    analogWrite(PWM_R, constrain(pwmR, 0, 255));
  } else {
    digitalWrite(DIR_R, !DIR_R_FWD);
    analogWrite(PWM_R, constrain(-pwmR, 0, 255));
  }
}