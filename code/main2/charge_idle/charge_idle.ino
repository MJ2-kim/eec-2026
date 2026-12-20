// =====================================================================
//  charge_idle.ino  -  충전할 때 올려 두는 "아무것도 안 하는" 스케치  (2026-12-21)
//  보드: Arduino Pro or Pro Mini, ATmega328P (5V, 16 MHz)
//
//  하는 일
//   1. 모터 핀 4개(5, 6, 8, 9)를 출력 LOW로 묶음 -> 모터 드라이버 입력이 떠 있지 않고 확실히 "정지"
//   2. LED를 3번 깜빡여서 "충전용 코드가 올라가 있다"는 표시
//   3. 아두이노를 잠자기(가장 깊은 절전)로 -> 아두이노가 먹는 전기를 최소로
//      (잠자는 동안에도 모터 핀은 LOW 그대로 유지돼요)
//
//  쓰는 법
//   - 충전 전에 이 코드를 업로드해 두고, 센서 Pw(2핀)와 모터 드라이버 커넥터를 뽑은 뒤 충전.
//     (센서 LED와 드라이버 승압 회로는 코드로 못 끄기 때문에 커넥터를 뽑아야 충전이 빨라져요)
//   - 다시 달리려면 주행 코드를 업로드하면 돼요. 잠자는 중이어도 업로드는 평소처럼 돼요
//     (업로드할 때 자동 리셋이 아두이노를 깨워요).
//   - 시리얼 출력: 57600, 켜질 때 한 줄만 나와요.
// =====================================================================

#include <avr/sleep.h>
#include <avr/power.h>

const uint8_t MOTOR_PINS[4] = {5, 8, 6, 9};   // L_PWM, L_DIR, R_PWM, R_DIR (12/21 새 메인보드 기준)
const uint8_t LED_PIN = 13;

void setup() {
  // 1. 모터 정지 상태로 고정 (가장 먼저)
  for (uint8_t i = 0; i < 4; i++) { pinMode(MOTOR_PINS[i], OUTPUT); digitalWrite(MOTOR_PINS[i], LOW); }

  Serial.begin(57600);
  Serial.println(F("[충전용] 모터 정지 고정, 아두이노 잠자기. 센서 Pw / 모터 드라이버 커넥터는 뽑고 충전하세요."));
  Serial.flush();   // 다 보내고 나서 잠들기

  // 2. 표시: LED 3번 깜빡
  pinMode(LED_PIN, OUTPUT);
  for (uint8_t k = 0; k < 3; k++) { digitalWrite(LED_PIN, HIGH); delay(150); digitalWrite(LED_PIN, LOW); delay(150); }
  digitalWrite(LED_PIN, LOW);

  // 3. 잠자기: 아날로그 변환기(ADC) 끄고, 가장 깊은 절전 모드
  ADCSRA = 0;                         // ADC 끄기
  power_all_disable();                // 타이머/시리얼 등 내부 장치 끄기 (핀 상태는 유지)
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  cli();                              // 깨울 인터럽트가 없으니 리셋 전까지 계속 잠듦
  sleep_enable();
  sleep_cpu();
}

void loop() {
  // 여기는 오지 않아요 (리셋되면 setup부터 다시 시작)
}
