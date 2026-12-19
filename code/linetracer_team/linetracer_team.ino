// ==================== 확인된 하드웨어 설정 ====================
// A0 센서가 흰 바닥에서 132로 이상 출력되므로 일단 제외 (수리 후 true로 변경)
const bool USE_A0 = true;

// 선을 반대로 피해가면 -1.0으로 변경
const float STEER_DIR = 1.0;

void setup() {
  pinMode(5, OUTPUT); // PWM L PIN
  pinMode(6, OUTPUT); // PWM R PIN
  pinMode(8, OUTPUT); // DIR L PIN (LOW: 전진, HIGH: 후진)
  pinMode(9, OUTPUT); // DIR R PIN (HIGH: 전진, LOW: 후진)

  digitalWrite(8, LOW);
  digitalWrite(9, HIGH);
  analogWrite(5, 0);
  analogWrite(6, 0);

  Serial.begin(115200);
  delay(100); // 기준 전압 안정화 대기

  // 첫 몇 번의 부정확한 ADC 값을 버리기 위한 더미 읽기
  for (int i = 0; i < 5; i++) {
    analogRead(A0);
  }
}

float P = 0;
float I = 0;
float D = 0;
float dt = 0.001;

float Kp = 1.0;
float Ki = 0.0;      // 한쪽 쏠림 방지를 위해 0으로 시작 (필요 시 조금씩 증가)
float Kd = 0.0001;
float prev_error = 0;
float MAX_I = 0.5;

unsigned long micro = 0;

void loop() {
  if (micro == 0) {
    micro = micros(); // 첫 루프 dt 튐 방지
  }

  const float MAX_SPEED = 128;
  const float MAX_PWM = 255;
  int PWM_L = 0;
  int PWM_R = 0;
  float IR[7] = {0};
  float IR_SUM = 0;
  float IR_WEIGHTED_SUM = 0;
  float IR_CENTER_WSUM = 0;

  // 측정값 반영: 흰 바닥(960~991 -> ~0.04) / 검은 선(91~768 -> 0.25~0.91)
  const float ir_thres_min[7] = {0.15, 0.15, 0.15, 0.15, 0.15, 0.15, 0.15};
  const float ir_thres_max[7] = {0.70, 0.70, 0.70, 0.70, 0.70, 0.70, 0.70};

  const float CENTER_WEIGHT[7] = {-0.25, 0, 0.25, 0.5, 0.25, 0, -0.25};
  const float ir_factor_offset = 0.0;
  const float ir_factor_gain = 1.0;

  for (int i = 0; i < 7; i++) {
    const int ANALOG_MAX = 1023;

    if (i == 0 && !USE_A0) {
      IR[i] = 0;
      continue;
    }

    // normalize (white -> 0, black -> 1)
    IR[i] = (float)(ANALOG_MAX - analogRead(A0 + i)) / ANALOG_MAX;
    IR[i] = (IR[i] - ir_thres_min[i]) / (ir_thres_max[i] - ir_thres_min[i]);

    // clamp
    IR[i] = constrain(IR[i], 0.0, 1.0);
    IR[i] += ir_factor_offset;
    IR[i] *= ir_factor_gain;

    IR_SUM += IR[i];
    IR_WEIGHTED_SUM += (3 - i) * IR[i];
    if (i >= 2 && i <= 4) {
      IR_CENTER_WSUM += CENTER_WEIGHT[i] * IR[i];
    }
  }

  const float FWD_SPEED = MAX_SPEED * 2.2 * IR_CENTER_WSUM;
  const float ROT_SPEED = MAX_SPEED * 1.0;

  // A0 제외 시 최대 IR_SUM은 6.0이므로 교차로 기준을 5.5로 조정
  float cross_thres = USE_A0 ? 6.5 : 5.5;

  if (IR_SUM > cross_thres * ir_factor_gain) {
    PWM_L = 60;
    PWM_R = 60;
    D = 0;
    prev_error = 0;
  } else if (IR_SUM > 0.1 * ir_factor_gain) {
    float dir_error = STEER_DIR * (IR_WEIGHTED_SUM / IR_SUM);
    const float MAX_DIR_ERROR = 3.0;

    float dir_error_norm = dir_error / MAX_DIR_ERROR;
    P = dir_error_norm;
    I += P * dt;
    I = constrain(I, -MAX_I, MAX_I);
    D = (P - prev_error) / dt;
    prev_error = P;

    float PID_SUM = (Kp * P) + (Ki * I) + (Kd * D);
    PWM_L = (int)(FWD_SPEED + (PID_SUM * ROT_SPEED));
    PWM_R = (int)(FWD_SPEED - (PID_SUM * ROT_SPEED));
  } else {
    P = 0;
    D = 0;
    prev_error = 0;
    PWM_L = 0;
    PWM_R = 0;
  }

  PWM_L = constrain(PWM_L, -MAX_PWM, MAX_PWM);
  PWM_R = constrain(PWM_R, -MAX_PWM, MAX_PWM);

  // 왼쪽 모터 출력 (DIR 8: LOW=전진, HIGH=후진 / 일반 PWM)
  int out_L = PWM_L;
  if (out_L < 0) {
    digitalWrite(8, HIGH);
    out_L = -out_L;
  } else {
    digitalWrite(8, LOW);
  }

  // 오른쪽 모터 출력 (DIR 9: HIGH=전진, LOW=후진 / 일반 PWM)
  int out_R = PWM_R;
  if (out_R < 0) {
    digitalWrite(9, LOW);
    out_R = -out_R;
  } else {
    digitalWrite(9, HIGH);
  }

  analogWrite(5, out_L);
  analogWrite(6, out_R);

  // 시리얼 디버그 (p: PWM, i: PID, s: 정규화 센서, S: 원시 센서)
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') {
      Serial.print(PWM_L);
      Serial.print(", ");
      Serial.println(PWM_R);
    } else if (c == 'i') {
      Serial.print(P, 3);
      Serial.print(", ");
      Serial.print(I, 3);
      Serial.print(", ");
      Serial.println(D, 3);
    } else if (c == 's') {
      for (int i = 0; i < 7; i++) {
        Serial.print(IR[i], 2);
        if (i < 6) Serial.print(", ");
      }
      Serial.println();
    } else if (c == 'S') {
      for (int i = 0; i < 7; i++) {
        Serial.print(analogRead(A0 + i));
        if (i < 6) Serial.print(", ");
      }
      Serial.println();
    }
  }

  // dt 갱신 (초 단위)
  unsigned long new_micro = micros();
  dt = (new_micro - micro) / 1000000.0;
  if (dt > 0.1) {
    dt = 0.1;
  } else if (dt < 0.000001) {
    dt = 0.000001;
  }
  micro = new_micro;
}