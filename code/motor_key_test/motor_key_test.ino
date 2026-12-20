// =====================================================================
//  motor_key_test.ino  -  시리얼 모니터에서 키를 눌러 모터를 돌려보는 테스트
//  보드: Arduino Pro or Pro Mini, ATmega328P (5V, 16 MHz)
//
//  사용법
//   1. 로봇을 들어서 바퀴가 바닥에 안 닿게 한다 (처음엔 꼭!)
//   2. 배터리를 켠다 (USB-시리얼만으로는 모터가 안 돈다)
//   3. 업로드 -> 도구 > 시리얼 모니터 -> 속도 115200 (다른 주행·센서 코드와 같은 통신 속도)
//   4. 위 입력칸에 글자를 치고 Enter (여러 글자를 한 번에 쳐도 차례로 실행)
//      줄 끝 설정은 New Line / Both NL & CR / No line ending 어느 것이든 된다
//
//  키
//   w 앞   s 뒤   a 제자리 왼쪽   d 제자리 오른쪽   x 또는 스페이스 = 정지
//   q 왼바퀴만 앞   z 왼바퀴만 뒤   e 오른바퀴만 앞   c 오른바퀴만 뒤
//   1~9 속도 (1=28 ... 9=252)   + / - 속도 20씩   0 = 255
//   h 계속 돌기 / 1초만 돌기 전환 (기본: 1초 뒤 자동 정지)
//   t 최소 PWM 찾기 (0부터 천천히 올림. 바퀴가 돌기 시작하면 아무 키)
//   r DIR 반전 확인 (DIR=HIGH, PWM=255 를 핀에 그대로 1초)
//   대문자 = 설정 바꾸기 (업로드 없이 바로 적용)
//   L 왼바퀴 방향 뒤집기   R 오른바퀴 방향 뒤집기
//   F "앞" DIR 레벨 LOW/HIGH 바꾸기   I DIR_INVERTS_PWM 바꾸기
//   p 지금 설정을 주행 코드에 붙여넣을 형태로 출력   ? 도움말
// =====================================================================

// ---- 핀 (line_tracer.ino / line_tracer_marker.ino 와 같음) ----
// 2026-12-18 실측: 보드의 5/8번 채널이 오른바퀴, 6/9번 채널이 왼바퀴에 연결돼 있음 (q/e 테스트)
const uint8_t L_PWM = 6;
const uint8_t L_DIR = 9;
const uint8_t R_PWM = 5;
const uint8_t R_DIR = 8;

// ---- 시작 설정 (테스트 중 대문자 키로 바꿀 수 있음) ----
bool L_INVERT = false;
bool R_INVERT = false;
uint8_t DIR_FORWARD_LEVEL = LOW;
bool DIR_INVERTS_PWM = false;

const unsigned int DEAD_TIME_US = 200;   // 방향 바꿀 때 잠깐 끄는 시간
const unsigned long PULSE_MS = 1000;     // 1초만 돌기 모드에서 도는 시간

int speed = 120;               // 지금 속도 (0~255)
bool hold = false;             // true = 계속 돌기
unsigned long stopAt = 0;      // 0 = 자동 정지 예약 없음
int8_t lDirState = -1, rDirState = -1;   // -1 = 모름 (다음에 DIR을 꼭 다시 씀)

// ---------------------------------------------------------------------
// speed: -255(뒤) ~ +255(앞). 주행 코드의 driveOne과 같은 방식
void driveOne(uint8_t pwmPin, uint8_t dirPin, int sp, bool invert, int8_t &dirState) {
  if (invert) sp = -sp;
  sp = constrain(sp, -255, 255);
  int8_t dir = (sp >= 0) ? 1 : 0;
  if (dir != dirState) {
    analogWrite(pwmPin, 0);
    delayMicroseconds(DEAD_TIME_US);
    digitalWrite(dirPin, dir ? DIR_FORWARD_LEVEL : !DIR_FORWARD_LEVEL);
    dirState = dir;
  }
  int duty = abs(sp);
  bool dirHigh = dir ? (DIR_FORWARD_LEVEL == HIGH) : (DIR_FORWARD_LEVEL == LOW);
  if (DIR_INVERTS_PWM && dirHigh) duty = 255 - duty;
  analogWrite(pwmPin, duty);
}

void setMotors(int left, int right) {
  driveOne(L_PWM, L_DIR, left,  L_INVERT, lDirState);
  driveOne(R_PWM, R_DIR, right, R_INVERT, rDirState);
}

void stopMotors() {
  setMotors(0, 0);
  stopAt = 0;
}

// 움직임 시작 + 화면에 출력
void go(int left, int right, const __FlashStringHelper *what) {
  setMotors(left, right);
  stopAt = hold ? 0 : millis() + PULSE_MS;
  if (stopAt == 0 && !hold) stopAt = 1;
  Serial.print(what);
  Serial.print(F("   왼 ")); Serial.print(left);
  Serial.print(F(" / 오른 ")); Serial.print(right);
  Serial.println(hold ? F("   (계속, x로 정지)") : F("   (1초)"));
}

void printSettings() {
  Serial.println(F("---- 주행 코드 1번 핀 설정에 이렇게 넣으세요 ----"));
  Serial.print(F("const bool L_INVERT = ")); Serial.print(L_INVERT ? F("true") : F("false")); Serial.println(';');
  Serial.print(F("const bool R_INVERT = ")); Serial.print(R_INVERT ? F("true") : F("false")); Serial.println(';');
  Serial.print(F("const uint8_t DIR_FORWARD_LEVEL = ")); Serial.print(DIR_FORWARD_LEVEL == HIGH ? F("HIGH") : F("LOW")); Serial.println(';');
  Serial.print(F("const bool DIR_INVERTS_PWM = ")); Serial.print(DIR_INVERTS_PWM ? F("true") : F("false")); Serial.println(';');
  Serial.print(F("(지금 속도 ")); Serial.print(speed); Serial.println(')');
}

void help() {
  Serial.println();
  Serial.println(F("===== 모터 키 테스트 ====="));
  Serial.println(F("로봇을 들어서 바퀴를 띄우고, 배터리를 켜세요."));
  Serial.println(F("w 앞 / s 뒤 / a 왼쪽 회전 / d 오른쪽 회전 / x 정지"));
  Serial.println(F("q 왼바퀴 앞 / z 왼바퀴 뒤 / e 오른바퀴 앞 / c 오른바퀴 뒤"));
  Serial.println(F("1~9, 0 속도 / + - 속도 20씩 / h 계속돌기 전환"));
  Serial.println(F("t 최소 PWM 찾기 / r DIR 반전 확인"));
  Serial.println(F("L R 바퀴 방향 뒤집기 / F 앞 DIR 레벨 / I DIR_INVERTS_PWM / p 설정 출력"));
  Serial.println(F("순서 추천: r -> q -> e -> w -> a,d -> t -> p"));
  Serial.println();
}

// r: 핀에 DIR=HIGH, PWM=255를 그대로 1초 (설정 무시)
void dirInvertCheck() {
  Serial.println(F("[r] DIR=HIGH, PWM=255 를 양쪽 핀에 그대로 1초 씁니다."));
  Serial.println(F("    바퀴가 멈춰 있거나 웅 소리만 -> DIR_INVERTS_PWM = true  (I 키로 바꾸기)"));
  Serial.println(F("    바퀴가 아주 세게 돈다        -> DIR_INVERTS_PWM = false"));
  analogWrite(L_PWM, 0); analogWrite(R_PWM, 0);
  delayMicroseconds(DEAD_TIME_US);
  digitalWrite(L_DIR, HIGH); digitalWrite(R_DIR, HIGH);
  analogWrite(L_PWM, 255); analogWrite(R_PWM, 255);
  delay(1000);
  analogWrite(L_PWM, 0); analogWrite(R_PWM, 0);
  lDirState = -1; rDirState = -1;   // 다음 명령 때 DIR을 다시 쓰게
  stopMotors();
  Serial.println(F("    끝."));
}

// t: 0부터 5씩 올리며 바퀴가 언제 돌기 시작하는지 찾기
void deadbandSweep() {
  Serial.println(F("[t] 양쪽 앞으로 PWM 0부터 5씩 올립니다. 바퀴가 돌기 시작하면 아무 키 + Enter"));
  while (Serial.available()) Serial.read();
  for (int p = 0; p <= 255; p += 5) {
    setMotors(p, p);
    Serial.print(F("  PWM ")); Serial.println(p);
    unsigned long t0 = millis();
    while (millis() - t0 < 300) {
      if (Serial.available()) {
        stopMotors();
        while (Serial.available()) Serial.read();
        Serial.print(F("  -> 바퀴가 돌기 시작한 PWM 약 ")); Serial.println(p);
        Serial.println(F("     (주행 속도는 이보다 넉넉히 높게. 시뮬레이터 '안 도는 최소 PWM'에 이 값)"));
        return;
      }
    }
  }
  stopMotors();
  Serial.println(F("  255까지 올렸어요. 그래도 안 돌면 배터리, 선, DIR 설정을 확인하세요."));
}

void handleKey(char k) {
  switch (k) {
    case 'w': go( speed,  speed, F("[w] 앞")); break;
    case 's': go(-speed, -speed, F("[s] 뒤")); break;
    case 'a': go(-speed,  speed, F("[a] 제자리 왼쪽 회전")); break;
    case 'd': go( speed, -speed, F("[d] 제자리 오른쪽 회전")); break;
    case 'q': go( speed, 0, F("[q] 왼바퀴만 앞")); break;
    case 'z': go(-speed, 0, F("[z] 왼바퀴만 뒤")); break;
    case 'e': go(0,  speed, F("[e] 오른바퀴만 앞")); break;
    case 'c': go(0, -speed, F("[c] 오른바퀴만 뒤")); break;
    case 'x': case ' ': stopMotors(); Serial.println(F("[x] 정지")); break;
    case '+': speed = min(255, speed + 20); Serial.print(F("속도 ")); Serial.println(speed); break;
    case '-': speed = max(0, speed - 20);   Serial.print(F("속도 ")); Serial.println(speed); break;
    case '0': speed = 255; Serial.println(F("속도 255")); break;
    case 'h': hold = !hold; stopMotors();
      Serial.println(hold ? F("계속 돌기 모드 (x로 정지)") : F("1초만 돌기 모드")); break;
    case 't': deadbandSweep(); break;
    case 'r': dirInvertCheck(); break;
    case 'L': L_INVERT = !L_INVERT; stopMotors(); lDirState = -1;
      Serial.print(F("L_INVERT = ")); Serial.println(L_INVERT ? F("true") : F("false")); break;
    case 'R': R_INVERT = !R_INVERT; stopMotors(); rDirState = -1;
      Serial.print(F("R_INVERT = ")); Serial.println(R_INVERT ? F("true") : F("false")); break;
    case 'F': DIR_FORWARD_LEVEL = (DIR_FORWARD_LEVEL == LOW) ? HIGH : LOW; lDirState = rDirState = -1; stopMotors();
      Serial.print(F("DIR_FORWARD_LEVEL = ")); Serial.println(DIR_FORWARD_LEVEL == HIGH ? F("HIGH") : F("LOW")); break;
    case 'I': DIR_INVERTS_PWM = !DIR_INVERTS_PWM; lDirState = rDirState = -1; stopMotors();
      Serial.print(F("DIR_INVERTS_PWM = ")); Serial.println(DIR_INVERTS_PWM ? F("true") : F("false")); break;
    case 'p': printSettings(); break;
    case '?': help(); break;
    case '\r': case '\n': break;
    default:
      if (k >= '1' && k <= '9') { speed = (k - '0') * 28; Serial.print(F("속도 ")); Serial.println(speed); }
      else { Serial.print(F("모르는 키: ")); Serial.println(k); }
  }
}

void setup() {
  pinMode(L_PWM, OUTPUT); pinMode(L_DIR, OUTPUT);
  pinMode(R_PWM, OUTPUT); pinMode(R_DIR, OUTPUT);
  stopMotors();
  Serial.begin(115200);   // 우리 코드 공통 통신 속도
  help();
  printSettings();
}

void loop() {
  while (Serial.available()) handleKey((char)Serial.read());
  if (stopAt != 0 && (long)(millis() - stopAt) >= 0) {
    stopMotors();
    Serial.println(F("  (자동 정지)"));
  }
}
