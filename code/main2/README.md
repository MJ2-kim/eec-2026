# code/main2 — 마커 버전 주행 코드 + 도구

보드: Arduino Pro or Pro Mini, ATmega328P (5V, 16 MHz) · 시리얼 **57600** (전부)
자세한 설명: [설명서.md](설명서.md) · 수정 기록: [CHANGELOG.md](CHANGELOG.md)

| 경로 | 무엇 |
|---|---|
| `main2.ino` | **주행 코드, 기본 속도 90** (= line_tracer_90), PWM 약 7.8 kHz. Arduino IDE에서 `main2` 폴더를 열면 이게 올라가요 |
| `line_tracer_150/` | 같은 코드, 빠른 버전: PWM 약 7.8 kHz, 기본 150 / 예고 130, KP 0.17 |
| `line_tracer_230/` | 가장 빠른 버전: 7.8 kHz, 기본 230 / 예고 130, 칸별 꺾는 양 150/500/800, KD 0.5 (20 ms 비교), 마커 뒤 곡선 주행, 역회전 제한 없음 |
| `line_tracer_200/` | 230 코드와 같고 기본 속도만 200 (꺾을 때 바깥 바퀴 여유가 있어서 더 안정적, 시뮬상 약 1.1초 느림) |
| `line_tracer_60/` | 같은 코드, 속도 60 값 (동작 확인용) |
| `sensor_tune/` | 센서 보정 전용 (모터 안 씀). `c` 보정 → `k`로 코드용 값 출력, `1`~`7` 한 핀만 보기 |
| `motor_key_test/` | 키보드로 모터 하나씩 돌리기 (`q` 왼바퀴, `e` 오른바퀴 …) |
| `charge_idle/` | 충전할 때 올려 두는 빈 코드 (모터 핀 LOW 고정 + 잠자기) |
| `sim/linetracer_sim.html` | 주행 코드 판단 로직을 옮긴 2D 시뮬레이터 (브라우저로 열기) |

## 주행 코드 공통 (main2 / 150 / 60)
- 모터 핀: **L = 5(PWM)/8(DIR), R = 6/9**, DIR LOW = 앞 (12/21 05:21 실차 확인, 팀 `linetracer_final`과 같음). 드라이버를 반대로 끼우면 바꿔야 함 → 업로드 뒤 `motor_key_test`의 `q`/`e`로 확인
- 출발: 선 위에 두면 **1.5초 뒤 자동 출발** → 1초 동안 가속 (`START_MODE`, `AUTO_DELAY_MS`, `START_RAMP_MS`)
- 센서 보정값: 코드 2-7 칸 (`CODE_CAL_*`, A6..A0 순서) → 없으면 EEPROM → 없으면 200/1000
- 출발 직전 흰색 비율로 보정값을 이번 주행에만 맞춤 (2-8, `START_SCALE_ON`)
- 역회전 최대 `MAX_REVERSE = 100`, 명령 변화 제한 `MAX_STEP = 255`(없음)

## 업로드할 때
배터리 커넥터는 뽑고, 시리얼 모니터는 닫고 업로드. 충전은 센서 Pw와 모터 드라이버 커넥터를 뽑고.
