// 키보드(시리얼 모니터)로 모터를 조종하면서 PWM 값 확인 — NN 승압 H-브리지 드라이버용
// 시리얼 모니터 115200 baud, 입력칸에 글자를 쓰고 Enter (여러 글자를 한 번에 보내도 순서대로 실행)
//
// 핀맵 (예시 주행 코드 기준): 왼쪽 PWM D5 / DIR D8, 오른쪽 PWM D6 / DIR D9
// 우리 드라이버: DIR이 방향을 정하고, PWM이 HIGH일 때 구동한다 (방향과 상관없이 같음)
//               → 역회전 때도 PWM 값을 뒤집지 않는다 (예시 코드의 PWM += 255는 우리 보드에 맞지 않음)
//
// 키
//   w = 전진   s = 후진   a = 제자리 좌회전   d = 제자리 우회전   x 또는 스페이스 = 정지
//   q = 전진하며 왼쪽으로   e = 전진하며 오른쪽으로
//   + = 속도 올리기(+15)   - = 속도 내리기(-15)
//   1~9 = 속도 10 %~90 %   0 = 100 %
//   [ = 왼쪽 모터만 보정 -5   ] = 왼쪽 모터만 보정 +5  (똑바로 안 갈 때 좌우 차이 맞추기)
//   p = 지금 상태 다시 출력
//
// 처음 시험할 때는 바퀴를 바닥에서 띄우고 하세요.

const uint8_t PWM_L = 5, DIR_L = 8;
const uint8_t PWM_R = 6, DIR_R = 9;

const bool DIR_FWD = 0;      // 예시 코드 기준 DIR = 0이 전진. 반대로 돌면 1로 바꾼다
const float VM_NOMINAL = 7.4; // 배터리 정격 (평균 전압 추정용)
const int RPM_NOLOAD = 300;   // N20 300 RPM (무부하, 대략적인 추정용)

int speed = 80;     // 기본 속도 (0~255)
int trimL = 0;      // 왼쪽 보정값
int cmdL = 0, cmdR = 0;  // -1 후진, 0 정지, 1 전진, 2 = 절반 속도 전진 (곡선용)
int outL = 0, outR = 0;  // 실제로 내보낸 값 (부호 = 방향)
bool lastDirL = DIR_FWD, lastDirR = DIR_FWD;

// 한 모터 구동: value는 -255 ~ +255
void driveOne(uint8_t pwmPin, uint8_t dirPin, int value, bool &lastDir) {
  value = constrain(value, -255, 255);
  bool dir = (value >= 0) ? DIR_FWD : !DIR_FWD;
  if (dir != lastDir) {
    // 방향을 바꿀 때는 PWM을 먼저 끄고 잠깐 기다린다 (데드타임 여유)
    analogWrite(pwmPin, 0);
    delay(5);
    digitalWrite(dirPin, dir);
    lastDir = dir;
  }
  analogWrite(pwmPin, abs(value));
}

void apply() {
  int sl = constrain(speed + trimL, 0, 255);
  int sr = constrain(speed, 0, 255);
  outL = (cmdL == 2) ? sl / 2 : cmdL * sl;
  outR = (cmdR == 2) ? sr / 2 : cmdR * sr;
  driveOne(PWM_L, DIR_L, outL, lastDirL);
  driveOne(PWM_R, DIR_R, outR, lastDirR);
  printState();
}

void printOne(const __FlashStringHelper *name, int v) {
  Serial.print(name);
  Serial.print(F(" PWM "));
  Serial.print(abs(v));
  Serial.print(F("/255 ("));
  Serial.print(abs(v) * 100L / 255);
  Serial.print(F(" %, "));
  if (v > 0) Serial.print(F("전진"));
  else if (v < 0) Serial.print(F("후진"));
  else Serial.print(F("정지"));
  Serial.print(F(", 평균 약 "));
  Serial.print(VM_NOMINAL * abs(v) / 255.0, 1);
  Serial.print(F(" V, 무부하 약 "));
  Serial.print((long)RPM_NOLOAD * abs(v) / 255);
  Serial.print(F(" RPM)"));
}

void printState() {
  printOne(F("왼쪽"), outL);
  Serial.print(F("  |  "));
  printOne(F("오른쪽"), outR);
  Serial.print(F("  |  설정 속도 "));
  Serial.print(speed);
  Serial.print(F(", 왼쪽 보정 "));
  Serial.println(trimL);
}

void setup() {
  pinMode(PWM_L, OUTPUT); pinMode(DIR_L, OUTPUT);
  pinMode(PWM_R, OUTPUT); pinMode(DIR_R, OUTPUT);
  analogWrite(PWM_L, 0); analogWrite(PWM_R, 0);
  digitalWrite(DIR_L, DIR_FWD); digitalWrite(DIR_R, DIR_FWD);
  Serial.begin(115200);
  Serial.println(F("키보드 모터 조종: w 전진, s 후진, a/d 회전, q/e 곡선, x 정지, +/- 속도, 1~0 속도 %, [/] 왼쪽 보정, p 상태"));
  printState();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case 'w': cmdL = 1;  cmdR = 1;  break;
    case 's': cmdL = -1; cmdR = -1; break;
    case 'a': cmdL = -1; cmdR = 1;  break;
    case 'd': cmdL = 1;  cmdR = -1; break;
    case 'q': cmdL = 2;  cmdR = 1;  break;
    case 'e': cmdL = 1;  cmdR = 2;  break;
    case 'x': case ' ': cmdL = 0; cmdR = 0; break;
    case '+': case '=': speed = min(speed + 15, 255); break;
    case '-': case '_': speed = max(speed - 15, 0); break;
    case '[': trimL -= 5; break;
    case ']': trimL += 5; break;
    case 'p': printState(); return;
    default:
      if (c >= '1' && c <= '9') speed = (c - '0') * 255 / 10;
      else if (c == '0') speed = 255;
      else return;  // Enter(줄바꿈) 등 다른 글자는 무시
  }
  apply();
}
