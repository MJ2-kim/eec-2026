// =====================================================================
//  linetracer_final_corner.ino  -  linetracer_final + 직각 코너 보완 (2026-12-21)
//  7센서 흰 바닥 대비 하락 비율 판정 + 4단계 조향, 전원 켜고 1.5초 뒤 출발
//  [직각 보완]
//   1) 한쪽으로만 넓게 검정(3개 이상) = 직각 코너 후보 -> 그쪽을 기억하고, 그동안은 끌려가지 않게 직진
//   2) 선이 사라지면 정지 대신: 기억한 코너 쪽(없으면 마지막으로 본 쪽)으로 제자리 회전해서 선을 찾음
//   3) 1.5초 동안 못 찾으면 정지
//  모터: 5번 PWM + 8번 DIR (L), 6번 PWM + 9번 DIR (R), DIR LOW = 앞으로 (12/21 05:21 실차: 핀 교체를 되돌림)
//  시리얼 디버그: DEBUG_PRINT = true (115200)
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
const int SLIGHT_SLOW  = 60;    // A2/A4: 안쪽 (확실히 감속해 차체 회전)
const int MID_FAST     = 155;   // A1/A5: 바깥쪽
const int MID_SLOW     = 0;     // A1/A5: 안쪽 정지
const int SHARP_FAST   = 155;   // A0/A6: 바깥쪽
const int SHARP_SLOW   = -75;   // A0/A6: 안쪽 약한 역회전 (급커브 대응)

// ==================== 4. 실측 기반 상대 보정값 (A0 ~ A6) ====================
// 각 센서의 흰 바닥 기준 비율 및 검은 선 판별 하락폭 (전압이 변해도 비율은 유지됨)
const float WHITE_SCALE[7] = {305.0, 317.0, 318.0, 320.0, 317.0, 302.0, 105.0};
const float DROP_THRES[7]  = {0.20,  0.12,  0.12,  0.08,  0.15,  0.16,  0.35};

// ==================== 5. 직각 코너 (추가) ====================
const int PIVOT_FAST = 155;                   // 선 찾을 때 바깥 바퀴
const int PIVOT_SLOW = -90;                   // 선 찾을 때 안쪽 바퀴 (역회전 = 제자리에 가깝게 돎)
const unsigned long GAP_HOLD_MS     = 40;     // 선이 이만큼 짧게 끊기면 직전 조향 유지 (잡음)
const unsigned long CORNER_MEMORY_MS = 600;   // 코너 후보를 본 뒤 이 시간 안에 선이 사라지면 코너로 봄
const unsigned long SEARCH_STOP_MS  = 1500;   // 이만큼 회전해도 못 찾으면 정지

int lastL = 0;
int lastR = 0;
unsigned long lastSeenMs = 0;
int lastSide = 1;            // 마지막으로 선이 치우쳤던 쪽 (pos 부호: +1 / -1)
int cornerSide = 0;          // 직각 코너 후보 쪽 (0 = 없음)
unsigned long cornerMs = 0;
unsigned long lastPrintMs = 0;

void setup() {
  pinMode(PWM_L, OUTPUT);
  pinMode(PWM_R, OUTPUT);
  pinMode(DIR_L, OUTPUT);
  pinMode(DIR_R, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);

  driveMotors(0, 0);
  if (DEBUG_PRINT) Serial.begin(115200);

  // 전원 ON 후 1.5초 대기 후 출발
  digitalWrite(LED_BUILTIN, HIGH);
  delay(1500);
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

  // 3-1. 직각 코너 후보: 한쪽으로만 넓게 검정 (A0~A2 쪽 2개 이상 + 반대쪽 없음)
  int rightBlack = isBlack[0] + isBlack[1] + isBlack[2];   // A0~A2 (pos + 쪽)
  int leftBlack  = isBlack[4] + isBlack[5] + isBlack[6];   // A4~A6 (pos - 쪽)
  // 가운데(A3)까지 이어져 있거나 한쪽 3개가 다 검정일 때만 (선이 그냥 끝쪽에 걸친 것과 구분)
  bool wide = (blackCount >= 3) &&
              ((rightBlack >= 2 && leftBlack == 0) || (leftBlack >= 2 && rightBlack == 0)) &&
              (isBlack[3] || rightBlack == 3 || leftBlack == 3);
  if (wide) {
    cornerSide = STEER_DIR * (rightBlack > 0 ? 1 : -1);
    cornerMs = millis();
  }

  // 3. 조향 제어 (직진 고정 조건 제거)
  if (wide) {
    // 코너 후보 위: 가지 쪽으로 끌려가지 않게 직진. 선이 끝나면(코너) 아래 "선 없음"에서 그쪽으로 회전,
    // 선이 계속 이어지면(마커/짧은 가지) 그냥 지나감
    pwmL = STRAIGHT_PWM;
    pwmR = STRAIGHT_PWM;
    lastL = pwmL;
    lastR = pwmR;
    lastSeenMs = millis();

  } else if (blackCount >= 1) {
    pos = STEER_DIR * ((float)weightedSum / blackCount);
    float absPos = fabs(pos);

    int fastSpd = STRAIGHT_PWM;
    int slowSpd = STRAIGHT_PWM;

    if (absPos < 0.5) {
      fastSpd = STRAIGHT_PWM;
      slowSpd = STRAIGHT_PWM;
    } else if (absPos < 1.5) {
      fastSpd = SLIGHT_FAST;
      slowSpd = SLIGHT_SLOW;
    } else if (absPos < 2.5) {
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

    if (fabs(pos) >= 1.0) lastSide = (pos > 0.0) ? 1 : -1;
    lastL = pwmL;
    lastR = pwmR;
    lastSeenMs = millis();

  } else {
    // 선 없음: 아주 짧으면 직전 조향 유지, 그다음은 코너 쪽(또는 마지막으로 본 쪽)으로 회전해서 찾기
    unsigned long lost = millis() - lastSeenMs;
    if (lost < GAP_HOLD_MS) {
      pwmL = lastL;
      pwmR = lastR;
    } else if (lost < SEARCH_STOP_MS) {
      int dir = (cornerSide != 0 && lastSeenMs - cornerMs < CORNER_MEMORY_MS) ? cornerSide : lastSide;
      pwmL = (dir > 0) ? PIVOT_FAST : PIVOT_SLOW;
      pwmR = (dir > 0) ? PIVOT_SLOW : PIVOT_FAST;
      pos = dir * 9;   // 디버그 표시용 (9 = 회전 중)
    } else {
      pwmL = 0;
      pwmR = 0;
    }
  }

  driveMotors(pwmL, pwmR);

  if (DEBUG_PRINT && (millis() - lastPrintMs >= 200)) {
    lastPrintMs = millis();
    Serial.print("BLK:[");
    for (int i = 0; i < 7; i++) {
      Serial.print(isBlack[i]);
      if (i < 6) Serial.print(" ");
    }
    Serial.print("] pos:");
    Serial.print(pos, 1);
    Serial.print(" corner:");
    Serial.print(cornerSide);
    Serial.print(" | PWM:");
    Serial.print(pwmL);
    Serial.print(",");
    Serial.println(pwmR);
  }

  delay(5);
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