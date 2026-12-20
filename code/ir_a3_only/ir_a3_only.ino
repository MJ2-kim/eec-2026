// A3 IR 센서 하나만 읽기 (가운데 센서, 왼쪽부터 4번)
// 시리얼 모니터 115200 baud. 모터는 정지 상태로 둔다
// 출력: 원시값(0~1023), 전압, 지금까지 최소/최대, 막대 그래프
// 키: r = 최소/최대 초기화, u = 내부 풀업 켜기/끄기 (기본 끔, 예시 코드와 같음)
//     시리얼 플로터(Tools > Serial Plotter)로 보면 그래프로도 보인다

const uint8_t PIN = A3;
bool pullup = false;
int mn = 1023, mx = 0;

void setup() {
  pinMode(5, OUTPUT); pinMode(6, OUTPUT);
  analogWrite(5, 0); analogWrite(6, 0);   // 모터 정지
  pinMode(PIN, INPUT);
  Serial.begin(115200);
  delay(100);
  Serial.println(F("A3 센서만 읽기. r = 최소/최대 초기화, u = 풀업 켜기/끄기"));
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r') { mn = 1023; mx = 0; }
    if (c == 'u') {
      pullup = !pullup;
      pinMode(PIN, pullup ? INPUT_PULLUP : INPUT);
      mn = 1023; mx = 0;
    }
  }

  analogRead(PIN);              // 첫 값은 버린다
  long acc = 0;
  for (int k = 0; k < 8; k++) acc += analogRead(PIN);
  int v = acc / 8;
  if (v < mn) mn = v;
  if (v > mx) mx = v;

  Serial.print(F("A3 "));
  Serial.print(v);
  Serial.print(F("  ("));
  Serial.print(v * 5.0 / 1023.0, 2);
  Serial.print(F(" V)  min "));
  Serial.print(mn);
  Serial.print(F("  max "));
  Serial.print(mx);
  Serial.print(F("  차이 "));
  Serial.print(mx - mn);
  Serial.print(pullup ? F("  [풀업 켬] ") : F("  [풀업 끔] "));
  int bars = v / 32;            // 0~31칸
  for (int k = 0; k < bars; k++) Serial.print('#');
  Serial.println();
  delay(100);
}
