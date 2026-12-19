void setup() {
  // put your setup code here, to run once:
  Serial.begin(115200);
}

void loop() {
  // put your main code here, to run repeatedly:
  float IR[7] = {0};

  const float ir_thres_min[7] = {0.81,0.75,0.05,0.05,0.86,0.91,0.06}; // 숫자 늘일 시 -> 흰색 감도 증가
  const float ir_thres_max[7] = {0.93,0.90,0.42,0.83,0.94,0.96,0.50}; // 숫자 줄일 시 -> 검은색 감도 증가
  const float ir_factor_offset = 0.0;
  const float ir_factor_gain = 1.0;

  for (int i = 0; i < 7; i ++) {
    const int ANALOG_MAX = 1023;

    // normalize
    IR[i] = analogRead(A0 + i);
    // IR[i] = (float) (ANALOG_MAX - analogRead(A0 + i)) / ANALOG_MAX;
    // IR[i] = (IR[i] - ir_thres_min[i]) / (ir_thres_max[i] - ir_thres_min[i]);

    // // clamp
    // IR[i] = IR[i] > 1 ? 1 : IR[i];
    // IR[i] = IR[i] < 0 ? 0 : IR[i];
    // // id 0 -> rightmost, id 3 -> center, id 6 -> leftmost
    // // white -> 0, black -> 1

    // IR[i] += ir_factor_offset;
    // IR[i] *= ir_factor_gain;
  }
  Serial.print((String) "i1:" + IR[0] + " i2:" + IR[1] + " i3:" + IR[2] + " i4:" + IR[3] + " i5:");
  Serial.println((String) "" + IR[4] + " i6:" + IR[5] + " i7:" + IR[6]);
  delay(1);
}
