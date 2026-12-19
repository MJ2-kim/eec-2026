void setup() {
  pinMode(5, OUTPUT); // PWM L PIN
  pinMode(6, OUTPUT); // PWM R PIN
  pinMode(8, OUTPUT); // DIR L PIN
  pinMode(9, OUTPUT); // DIR R PIN

  digitalWrite(8, 0);
  digitalWrite(9, 0);

  Serial.begin(115200);

  delay(100);                 // 기준 전압 안정화 대기

  // 첫 몇 번의 부정확한 ADC 값을 버리기 위한 더미 읽기
  for(int i = 0; i < 5; i++) {
    analogRead(A0);
  }
}

float P = 0;
float I = 0;
float D = 0;
float dt = 0.001;

float Kp = 1.0;
float Ki = 2.0;
float Kd = 0.0001;
float prev_error = 0;
float MAX_I = 0.5;

unsigned long micro;

void loop() {
  // analogWrite(5, a);
  // analogWrite(6, b);
  // Serial.println("0");
  const float MAX_SPEED = 128;
  const float MIN_START_PWM = 0;
  const float MAX_PWM = 255;
  int PWM_L = 0;
  int PWM_R = 0;
  float IR[7] = {0};
  float IR_SUM = 0;
  float IR_WEIGHTED_SUM = 0;
  float IR_CENTER_WSUM = 0;
  
  // const float ir_thres_min[7] = {0,0,0,0,0,0,0}; // 숫자 늘일 시 -> 흰색 감도 증가
  // const float ir_thres_max[7] = {1,1,1,1,1,1,1}; // 숫자 줄일 시 -> 검은색 감도 증가
  
  // const float ir_thres_min[7] = {0.86,0.72,0.72,0.72,0.72,0.95,0.73}; // 숫자 늘일 시 -> 흰색 감도 증가
  // const float ir_thres_max[7] = {0.95,0.75,0.75,0.80,0.75,1.0,0.88}; // 숫자 줄일 시 -> 검은색 감도 증가
  
  const float ir_thres_min[7] = {0.62,0.62,0.62,0.62,0.62,0.62,0.62}; // 숫자 늘일 시 -> 흰색 감도 증가
  const float ir_thres_max[7] = {0.63,0.63,0.63,0.63,0.63,0.63,0.63}; // 숫자 줄일 시 -> 검은색 감도 증가

  const float CENTER_WEIGHT[7] = {-0.25,0,0.25,0.5,0.25,0,-0.25};
  const float ir_factor_offset = 0.0;
  const float ir_factor_gain = 1.0;

  for (int i = 0; i < 7; i ++) {
    const int ANALOG_MAX = 1023;

    // normalize
    IR[i] = (float) (ANALOG_MAX - analogRead(A0 + i)) / ANALOG_MAX;
    IR[i] = (IR[i] - ir_thres_min[i]) / (ir_thres_max[i] - ir_thres_min[i]);

    // clamp
    IR[i] = IR[i] > 1 ? 1 : IR[i];
    IR[i] = IR[i] < 0 ? 0 : IR[i];
    // id 0 -> rightmost, id 3 -> center, id 6 -> leftmost
    // white -> 0, black -> 1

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

  if (IR_SUM > 6.5 * ir_factor_gain) {
    PWM_L = 25;
    PWM_R = 25;
    D = 0;
    prev_error = 0;
  } else if (IR_SUM > 0.1 * ir_factor_gain) {
    float dir_error = IR_WEIGHTED_SUM;
    const float MAX_DIR_ERROR = 1;
    
    // if dir_error = -3 -> PWM_R = MAX, PWM_L = -MAX
    // if dir_error = 3 -> PWM_L = MAX, PWM_R = -MAX
    float dir_error_norm = dir_error / MAX_DIR_ERROR;
    P = dir_error_norm;
    I += P * dt;
    I = I > MAX_I ? MAX_I : I < -MAX_I ? -MAX_I : I; // clamp
    D = (P - prev_error) / dt;
    prev_error = P;
    float PID_SUM = (Kp * P) + (Ki * I) + (Kd * D);
    PWM_L = FWD_SPEED + (PID_SUM * ROT_SPEED);
    PWM_R = FWD_SPEED - (PID_SUM * ROT_SPEED);
  } else {
    P = 0;
    D = 0;
    prev_error = 0;
    float PID_SUM = (Kp * P) + (Ki * I) + (Kd * D);
    PWM_L = FWD_SPEED + (PID_SUM * ROT_SPEED);
    PWM_R = FWD_SPEED - (PID_SUM * ROT_SPEED);
  }

  PWM_L = PWM_L > MAX_PWM ? MAX_PWM : PWM_L < -MAX_PWM ? -MAX_PWM : PWM_L;
  PWM_R = PWM_R > MAX_PWM ? MAX_PWM : PWM_R < -MAX_PWM ? -MAX_PWM : PWM_R;
  if (PWM_L < 0) {
    digitalWrite(8, 1);
    PWM_L += 255;
  } else {
    digitalWrite(8, 0);
  }
  if (PWM_R < 0) {
    digitalWrite(9, 1);
    PWM_R += 255;
  } else {
    digitalWrite(9, 0);
  }
  analogWrite(5, PWM_L);
  analogWrite(6, PWM_R);
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') {
      Serial.println((String) "" + PWM_L + ", " + PWM_R);
    } else if (c == 'i') {
      Serial.println((String) "" + P + ", " + I + ", " + D);
    } else if (c == 's') {
      Serial.print((String) "" + IR[0] + ", " + IR[1] + ", " + IR[2] + ", " + IR[3] + ", ");
      Serial.println((String) "" + IR[4] + ", " + IR[5] + ", " + IR[6]);
    } else if (c == 'S') {
      Serial.print((String) "" + analogRead(A0) + ", " + analogRead(A1) + ", " + analogRead(A2) + ", " + analogRead(A3) + ", ");
      Serial.println((String) "" + analogRead(A4) + ", " + analogRead(A5) + ", " + analogRead(A6));
    }
  }

  // Serial.print((String) "" + IR[0] + ", " + IR[1] + ", " + IR[2] + ", " + IR[3] + ", ");
  // Serial.println((String) "" + IR[4] + ", " + IR[5] + ", " + IR[6]);
  // Serial.println((String) "" + IR[4] + ", " + IR[5] + ", " + IR[6] + " IR_SUM:" + IR_SUM + ", PWM:" + PWM_L + ", " + PWM_R);


  // 검정 -> 200, 하양 -> 1000
  unsigned long new_micro = micros();
  dt = ((double) new_micro - micro) / 1000000;
  if (dt > 1000000) {
    dt = 1000000;
  } else if (dt < 0.000001) {
    dt = 0.000001;
  }
  micro = new_micro;
}
