// =====================================================================
//  line_tracer_230.ino  -  마커 버전, 기본 속도 230 세팅  (2026-12-21)
//  line_tracer_150.ino(7.8 kHz, 모터 핀 L=6/9 R=5/8)를 복사해서 2번 튜닝값만 바꿈
//
//  [속도 230 값 고른 근거 - 시뮬레이터, 12/21, 지금 코드 설정 그대로(출발 가속 1초, 7.8 kHz)]
//   설명서 6번의 230 이론값(KP 0.17, KD 0.8, 예고 150)은 역회전 100 제한에서 트랙 1 14.8초, 마커 8.2개, 선 놓침 1.1번
//   KP 0.13~0.40 x KD 0.8~1.6 x 예고 120/150/180 x 역회전 100/150/255 를 돌려 봄 (잡음 8/25/45 x 씨앗 3개, 모두 완주)
//   -> 고른 값 (KP 0.30, KD 0.8, 예고 180, 역회전 제한 없음): 트랙 1 약 14.5초, 마커 10.2개, 선 놓침 0.2번 / 트랙 2 약 13.1초
//   역회전 제한(100)이 가장 큰 차이: 230으로 커브를 돌 때 안쪽 바퀴를 세게 뒤로 돌려야 함
//  !! 실제 센서는 거의 켜짐/꺼짐이라 KP가 크면 좌우로 흔들릴 수 있어요. 흔들리면 KP 0.25 -> 0.20
//  !! 역회전에서 리셋되면 배터리 전압(7.4 V 이상)부터 보고, 그래도 나면 MAX_REVERSE 150
//  12/21: 지그재그 대책으로 칸별 꺾는 양(2-1b, STEER_TABLE) 추가 - 일반 모드는 KP 대신 150/500/800
//  12/21 실차 뒤: 3·5번 200 -> 150, 예고 180 -> 130, 마커 뒤 선 끊기면 곡선 주행(2-3b, 팀원 main3 방식)
//  12/21 직선 와리가리: KD를 20 ms 전 위치와 비교(D_SPAN_MS), KD 0.8 -> 0.5
//  12/21 직선 잔떨림: D 비교 40 ms, KD 0.25, 예고 KD 0.2  (= 후보 2, line_tracer_230_c2)
//  12/21 예고 150 실차: 떨림 늘고 느려지고 한 바퀴 회전까지 -> 후보 2(예고 130)로 되돌림
//  12/21 후보 2 재시험(10:24, 8.0~8.4 V): 직각 코너 지나쳐 180° 회전 -> 선 놓치면 80 ms 뒤로 간 뒤 회전 (LOST_BACK_MS)
//
//  원본(상태 없는 기본 PD 버전): ../line_tracer/line_tracer.ino  <- 그대로 둠
//  보드: Arduino Pro or Pro Mini, ATmega328P (5V, 16 MHz)
//  PWM: 12/21 약 7.8 kHz로 변경 (0번 항목, PWM_7K8) - main2와 같은 방식
//
//  트랙 관찰:
//   - 급커브 약 5~6 cm 앞, 선 옆에 짧은 가지(마커)가 있음
//   - 마커가 왼쪽 -> 곧 우회전 / 마커가 오른쪽 -> 곧 좌회전
//   - 함정: 우측 하단의 각진 좌회전 코너는 마커가 없음
//
//  원칙: "마커는 힌트, 센서가 우선"
//   - 선이 보이면 항상 센서(PD)를 따라감. 마커는 속도/게인만 바꿈
//   - 선을 잃었을 때도 센서가 본 증거(넓어진 쪽, 마지막 위치)가 먼저,
//     증거가 없을 때만 마커가 알려준 방향을 씀
//
//  상태 (LED: 일반=꺼짐, 예고/회전=켜짐)
//   [일반] --마커 확인--> [예고] --선 끊김--> [회전] --선 찾음--> [일반]
//   [예고] --커브 완료(오차가 벌어졌다 돌아옴) / 시간 초과--> [일반]
//   [일반] --선 끊김--> [회전] (마지막으로 본 쪽으로)
//   [예고]/[회전]에서 [일반]으로 돌아오면 속도를 천천히 회복 (RAMP_MS)
//
//  !! 아직 실주행 검증 전이에요. 2번 튜닝값은 전부 출발점일 뿐이에요.
//
//  [2026-12-20 추가] 출발 대기 + 보정 저장 (2-6, 7번)
//   - 전원을 켜도 모터는 안 돌고 "대기" (BMS 사고 재발 방지)
//   - 보정은 실제 트랙 위에서 미리 한 번: 시리얼 모니터에서 'c' -> EEPROM에 저장 (전원 꺼도 남음)
//   - 출발: START_PAPER = 종이 위에 두었다가 종이를 빼면 / START_AUTO = 선 위에 가만히 두면 몇 초 뒤
//   - 달리다가 선을 못 찾아 멈추면 다시 "대기" (들어서 내려놔도 저절로 안 달림)
// =====================================================================

#include <EEPROM.h>

// ---------------------------------------------------------------------
// 1. 핀 설정  (수업 예제 코드 기준, line_tracer.ino와 같음)
// ---------------------------------------------------------------------
const uint8_t NUM_SENSORS = 7;
// 왼쪽 센서부터 오른쪽 순서 (예제: A0 = 맨 오른쪽, A6 = 맨 왼쪽)
const uint8_t SENSOR_PINS[NUM_SENSORS] = {A6, A5, A4, A3, A2, A1, A0};
// 검은 선 위에서 값이 커지면 true (예제: 검정 약 200, 하양 약 1000 -> false)
const bool LINE_READS_HIGH = false;

// 1-1. 센서 끄기 (12/20 추가): 고장 난 센서를 false로 두면 항상 "흰색"으로 보고 위치 계산에서 빠짐
//      보정값 검사(차이 50 이상)에서도 빠져서, 그 센서 하나 때문에 저장값 전체가 버려지지 않음
//      예) 맨 왼쪽이 값이 흘러내리면 {false, true, true, true, true, true, true}
//      주의: 끄면 그쪽 끝의 마커/넓어짐을 덜 정확하게 봐요. 고칠 수 있으면 하드웨어로 고치는 게 먼저
// 12/21: A5를 잠깐 껐다가, 다시 보정해서 차이 118이 나와 다시 켬 (7개 모두 사용)
const bool SENSOR_ON[NUM_SENSORS] = {true, true, true, true, true, true, true};

// 2026-12-18 실측: 보드의 5/8번 채널이 오른바퀴, 6/9번 채널이 왼바퀴에 연결돼 있음 (q/e 테스트)
// 2026-12-21: 새 메인보드에서는 반대 -> 5/8 = 왼바퀴, 6/9 = 오른바퀴 (팀원 코드가 이 핀으로 주행 성공)
// 2026-12-21 저녁: 모터 드라이버를 반대로 다시 끼워서 또 바뀜 -> 6/9 = 왼바퀴, 5/8 = 오른바퀴 (팀원 linetracer_final 기준)
// 2026-12-21 05:21 실차 재확인(팀원 저장소 linetracer_final): 6/9로 바꿨더니 선이 왼쪽일 때 왼바퀴가 빨라짐
//   -> 다시 5/8 = 왼바퀴, 6/9 = 오른바퀴. 업로드 뒤 motor_key_test q(왼) / e(오른)로 꼭 확인
//   드라이버를 다시 원래대로 끼우면 L=5/8, R=6/9로 되돌리기
// 2026-12-21 밤: 출발하자마자 제자리 회전 -> 7.8 kHz로 잘 달리는 팀원 코드(line_tracer_90_fast8)와 같게 L=6/9, R=5/8로 바꿈
const uint8_t L_PWM = 6;
const uint8_t L_DIR = 9;
const uint8_t R_PWM = 5;
const uint8_t R_DIR = 8;
const bool L_INVERT = false;   // "앞으로"인데 뒤로 돌면 true
const bool R_INVERT = false;
const uint8_t DIR_FORWARD_LEVEL = LOW;   // 앞으로 = DIR LOW (예제와 같은 약속)
// false: PWM 듀티 = 속도 (우리 회로 분석) / true: DIR=1이면 PWM이 거꾸로 (예제 방식)
// 확인법: DIR=1, PWM=255에서 모터가 멈추면 true, 세게 돌면 false
const bool DIR_INVERTS_PWM = false;

const uint8_t LED_PIN = 13;   // 상태 표시. 안 쓰려면 255

// ---------------------------------------------------------------------
// 2. 튜닝값
// ---------------------------------------------------------------------
// 2-1. 일반 주행
int   BASE_SPEED = 230;       // 일반 모드 기본 속도 (0~255). 12/21 시뮬레이터 기준 230
float KP = 0.30;              // 시뮬: 0.17은 마커 8개대·선 놓침 1번, 0.30이 마커 9~10개. 실차에서 흔들리면 0.25 -> 0.20
float KD = 0.25;              // 12/21: D_SPAN_MS 40(아래)과 짝. 직선 잔떨림 대책으로 0.5 -> 0.25 (아래 설명)
// KD 비교 시간 (12/21): D를 '바로 전(2 ms)'이 아니라 '20 ms 전' 위치와 비교
//   실제 센서는 거의 켜짐/꺼짐이라 선 위치가 계단으로 바뀜 -> 바로 전과 비교하면 칸이 바뀌는 2 ms 한 번만 튀고 끝
//   20 ms 전과 비교하면 그 효과가 20 ms 동안 이어져서, 비스듬히 가운데로 오고 있을 때 미리 핸들을 풀어 줌
//   시뮬(센서 점 1 mm + 모터 반응 150 ms로 실제처럼 흔들리는 조건, 직선 2.3초): 2 ms/KD 0.8 넘나듦 9번 -> 20 ms/KD 0.5 1.6번,
//   같은 시간에 간 거리 758 -> 976 mm. 전체 트랙도 완주 7~8/9 -> 9/9, 선 놓침 3.4 -> 0.2번
//   2로 두면 예전 방식(바로 전과 비교). 너무 길게(40 이상) + KD 크게 하면 굼떠져서 느려짐
//   12/21 실차 뒤(직선에서 작게 떨림): 선 위치가 0 -> 500으로 뚝 바뀌는 순간 D가 KD x 500 = 250으로 3·5번 꺾는 양보다 커서 핸들이 떨림
//   -> 비교 시간 20 -> 40 ms, KD 0.5 -> 0.25 (D가 작고 길게). 시뮬(거친 조건): 핸들 뒤집힘 초당 3.4 -> 0번,
//   크게 비껴났을 때 넘나듦 1.4 -> 0.9번, 트랙1 완주 3/9 -> 9/9. 예고 모드 KD도 같은 비교 시간이라 0.8 -> 0.2
const unsigned long D_SPAN_MS = 40;
const uint8_t D_SPAN_LOOPS = (D_SPAN_MS / 2 < 1) ? 1 : (D_SPAN_MS / 2 > 32 ? 32 : D_SPAN_MS / 2);   // 제어 주기 2 ms 기준
// 2-1b. 칸별 꺾는 양 (12/21): 일반 모드에서 KP x 오차 대신, 선이 어느 센서에 있는지로 꺾는 양을 정함
//   선이 4번(가운데) 0 / 3·5번(한 칸) STEER_1 / 2·6번(두 칸) STEER_2 / 1·7번(끝) STEER_3, 센서 사이는 직선으로 이음
//   KP 0.30이면 300 / 600 / 900이라 한 칸만 벗어나도 안쪽 바퀴가 역회전 -> 지그재그. 가운데 쪽을 덜 꺾게 함
//   시뮬(센서 점 3·6 mm): 200/500/800이 KP 0.30보다 선 놓침·흔들림이 적고 마커도 9.6~9.9개.
//   가운데를 더 약하게(100~150) 하면 완만한 커브에서 늦게 꺾여 선을 놓침
//   실차: 직선에서 아직 흔들리면 STEER_1을 200 -> 150, 커브에서 바깥으로 밀리면 STEER_2/3을 올리기
//   예고 모드(마커 뒤)는 예전처럼 SHARP_KP를 씀. false면 예전 KP 방식
const bool STEER_TABLE = true;
const int  STEER_1 = 130;   // 3·5번 (한 칸). 12/21 실차: 150에서 좌우 보정은 잡혔지만 직선 감속이 남아 130. 오른쪽 아래 마커 없는 직각 코너에서 선을 놓치면 150으로
const int  STEER_2 = 500;   // 2·6번 (두 칸)
const int  STEER_3 = 800;   // 1·7번 (끝)
const int MAX_SPEED = 255;
const bool KEEP_DIFF = true;   // true: 255 넘친 만큼 반대쪽 바퀴에서 빼서 회전 세기 유지 (false = 예전처럼 그냥 자름)

// 2-2. 마커 / 급커브 예고 모드
const bool USE_MARKERS = true;   // false: 마커 무시 (일반+회전만)
int   SHARP_SPEED = 130;         // 예고 모드 속도. 12/21 실차: 150으로 올렸더니 지그재그에서 한 바퀴 돎 -> 130 고정
float SHARP_KP = 0.15;           // 예고 모드 KP
float SHARP_KD = 0.2;            // 예고 모드 KD. 12/21: D 비교 시간 40 ms에 맞춰 0.8 -> 0.2 (0.8이면 커브에서 굼떠서 트랙1 0.7초 느림 - 시뮬)
const unsigned long SHARP_TIMEOUT_MS = 300;  // 예고 유지 최대 시간 (400이면 지그재그에서 마커를 놓침 - 시뮬레이터)
                                             // 대략 (마커~코너 6cm + 여유) / 예고 속도
const unsigned long BRAKE_MS = 0;   // 마커 확인 직후 역방향 감속 시간 (0 = 안 씀)
const int BRAKE_SPEED = 120;        //   우리 회로는 브레이크 모드가 없어서 필요할 수도
const unsigned long RAMP_MS = 300;  // 급커브 뒤 SHARP_SPEED -> BASE_SPEED 회복 시간

// 2-3. 선을 잃었을 때 제자리 회전
const int SPIN_SPEED = 130;
const unsigned long SPIN_STOP_MS = 1500;  // 이만큼 못 찾으면 정지
// 12/21 실차(10:24 영상): 오른쪽 마커 없는 직각 코너를 지나친 뒤 제자리 회전 -> 센서(바퀴축 4 cm 앞)가 나가는 길에 안 닿고
//   180° 돌아 들어온 길을 잡아서 거꾸로 감. -> 예고 없이 선을 놓치면 회전 전에 잠깐 뒤로 가서 센서를 코너 위로 되돌림
//   시뮬: 다시 찾느라 도는 각도 30° -> 8~12°, 한 바퀴 +0.1초. 마커 뒤 곡선 주행(2-3b)에는 안 씀
const unsigned long LOST_BACK_MS = 80;     // 0 = 안 씀 (예전처럼 바로 회전). 코너에서 아직 지나치면 120
const int LOST_BACK_SPEED = 180;           // 그때 뒤로 가는 속도
const int SIDE_TRUST_ERR = 1500;  // 예고 중 선을 잃었을 때, 마지막 위치가 이만큼
                                  // 한쪽으로 치우쳐 있었으면 마커보다 그쪽을 믿음

// 2-3b. 마커 예고 뒤 선이 끊겼을 때: 제자리 회전 대신 앞으로 가며 곡선으로 돎 (12/21, 팀원 main3 방식)
//   지그재그 코스에서 코너를 지나친 뒤 제자리 회전이 반대로 시작되면 한 바퀴를 돌아서 넣음
//   (예고 없이 선이 끊긴 일반 상황은 2-3처럼 제자리 회전 그대로)
const bool ARC_AFTER_MARKER = true;       // false: 예전처럼 제자리 회전
const int  ARC_OUTER = 120;               // 바깥 바퀴 (앞으로)
const int  ARC_INNER = 20;                // 안쪽 바퀴 (앞으로). 작을수록 급하게. 코너를 못 돌고 바깥으로 나가면 낮추기
const unsigned long ARC_STOP_MS = 1000;   // 이만큼 돌아도 선을 못 찾으면 정지

// 2-4. 센서 판단 기준 (실제 트랙에서 DEBUG_PRINT로 보고 조정)
const int DARK_TH = 500;            // 보정값(0~1000)이 이보다 크면 "검정"
const uint8_t LINE_MAX_WIDTH = 2;   // 보통 선 하나가 덮는 센서 수
                                    // 이보다 넓으면 "옆으로 넓어짐"(마커/코너/출발선)
const uint8_t MARKER_MIN_LOOPS = 3; // 넓어짐이 이만큼 연속돼야 마커로 인정 (잡음 거르기)
const uint8_t MARKER_CONFIRM_LOOPS = 5; // 마커 후보 뒤 선이 이만큼 더 이어져야 진짜 마커
                                    // (그 사이 선이 사라지면 그쪽으로 꺾이는 코너였던 것.
                                    //  V자 코너 꼭짓점을 마커로 착각해 역주행하던 문제 - 시뮬레이터에서 발견)
const unsigned long CROSS_IGNORE_MS = 150; // 가로선(출발선/교차로) 뒤 이 시간 동안 마커 판정 안 함 (250이면 트랙2 교차로 뒤 마커를 놓침)
                                    // (가로선에 비스듬히 들어가고 나올 때 한쪽만 넓어 보여서
                                    //  마커로 착각하는 문제 - 시뮬레이터에서 발견)
const int TURN_START_ERR = 1500;    // 예고 방향으로 오차가 이만큼 벌어지면 "커브 시작"
const int TURN_END_ERR = 500;       // 커브 시작 뒤 오차가 이 안으로 들어와서
const uint8_t TURN_END_LOOPS = 5;   //   이만큼 연속 유지되면 "커브 완료"

// 2-5. 기타
const unsigned long LOOP_US = 2000;       // 제어 주기 2 ms
const unsigned int  DEAD_TIME_US = 100;   // 방향 바꿀 때 PWM 0 유지 시간
const unsigned long START_RAMP_MS = 1000; // 출발 안전장치: 출발 후 이 시간 동안 모터 출력을 0% -> 100%로 천천히 올림 (0 = 안 씀)
                                          // 조향 비율은 그대로 두고 전체 세기만 줄여서, 출발할 때도 선은 따라가요
const int MAX_REVERSE = 255;          // 역회전 제한 없음 (230에서는 100이면 커브를 덜 꺾어서 선을 놓침 - 시뮬). 리셋되면 150
                                      //   아두이노가 리셋됐음 (팀원 코드는 -75까지만 씀). 커브를 못 돌면 100까지 올려 보기
const int MAX_STEP = 255;             // 12/21 실차: 제한 없음. 핸들이 자잘하게 떨리면 40 -> 25
                                      //   앞 <-> 뒤로 바뀔 때 0을 거쳐 부드럽게. 멈춤(0)은 바로 적용
const bool CALIBRATE_BY_HAND = true;      // 'c' 보정 때 true: 3초 동안 손으로 선 위를 좌우로 밀기 / false: 제자리에서 좌우로 돎
                                          // (12/20: 노트북 선이 꽂힌 채로 모터가 도는 게 위험해서 손 보정. sensor_tune으로 해도 됨)
const int  CAL_SPEED = 90;
const bool MOTORS_ON   = true;   // false: 모터 안 돌림 (손으로 밀며 마커 감지 테스트)
const bool DEBUG_PRINT = false;  // true: 상태 변화/센서값 시리얼 출력

// 2-6. 출발 방식  (2026-12-20 조교님 확인: 출발선을 지날 때부터 시간을 잼,
//      움직이기 전에는 종이로 센서를 가려도 됨, 보정은 미리 해 둬야 함)
enum StartMode : uint8_t { START_PAPER, START_AUTO };
const StartMode START_MODE = START_AUTO;    // 12/21: 자동 출발로 바꿈 (선 뽑을 때 리셋돼도 다시 출발하게)   // START_PAPER: 종이를 빼면 출발 / START_AUTO: 선 위에 두면 몇 초 뒤 출발
enum PaperColor : uint8_t { PAPER_WHITE, PAPER_BLACK };
const PaperColor PAPER_COLOR = PAPER_WHITE; // 로봇을 들었을 때 센서가 "검정"으로 읽히면 흰 종이(기본),
                                            // "흰색"으로 읽히면 검은 종이로 바꾸기 ('s' 키로 확인)
const unsigned long PAPER_ARM_MS   = 500;   // 종이가 이만큼 깔려 있어야 "준비 완료"
const unsigned long PAPER_LINE_MS  = 20;    // 종이를 뺀 뒤 선이 이만큼 보이면 출발 (잡음 거르기)
const unsigned long AUTO_DELAY_MS  = 1500;  // 자동 출발: 선이 계속 보인 지 이만큼 지나면 출발
const unsigned long OTHER_RESET_MS = 300;   // 이보다 오래 다른 게 보이면 (들어올림 등) 처음부터 다시
const int     START_DARK_TH  = 500;         // 대기 중 "검정" 기준 (보정값 0~1000)
const uint8_t START_LINE_MAX = 3;           // 붙어 있는 검정 센서가 1~3개면 "선"
const uint16_t DEFAULT_CAL_MIN = 200;       // 저장된 보정값이 없을 때 쓸 값 (검정 약 200)
const uint16_t DEFAULT_CAL_MAX = 1000;      //                              (흰색 약 1000)
enum Look : uint8_t { SEE_WHITE, SEE_LINE, SEE_DARK, SEE_OTHER };   // 대기 중 센서가 본 것

// 2-7. 코드에 넣는 보정값 (12/21 추가)
//   sensor_tune에서 c(보정) 하면 아래 4줄과 같은 모양의 코드가 출력돼요 (k로 다시 출력).
//   그걸 복사해서 아래 4줄에 덮어쓰고 업로드하면, 켤 때마다 이 값을 써요 (EEPROM보다 우선).
//   CODE_CAL_READY = false 이면 예전처럼 EEPROM에 저장된 값 -> 없으면 200/1000 기본값.
//   순서: A6, A5, A4, A3, A2, A1, A0 (= SENSOR_PINS 순서, 로봇 왼쪽 -> 오른쪽)
// 12/21 3차: 팀원 주행 성공 코드의 기준값을 우리 형식으로 바꿈 (흰색 = WHITE_SCALE, 검정 = 흰색 x (1 - 2 x DROP_THRES)
//   -> 검정/흰색 가운데(= 우리 검정 기준 500)가 팀원 코드의 검정 판단 기준과 같아짐)
//   바로 전(2차, sensor_tune 실측): MIN {60, 181, 208, 236, 211, 204, 131} / MAX {318, 299, 323, 324, 323, 320, 320}
const bool CODE_CAL_READY = true;
const uint16_t CODE_CAL_MIN[NUM_SENSORS] = {32, 205, 222, 269, 242, 241, 183};   // 검정 (A6..A0)
const uint16_t CODE_CAL_MAX[NUM_SENSORS] = {105, 302, 317, 320, 318, 317, 305};   // 흰색 (A6..A0)

// 2-8. 출발 직전 흰색 비율 보정 (12/21 추가)
//   출발할 때 로봇은 선 가운데에 가만히 있어요. 그때 "흰 바닥을 보고 있는 센서들"의 지금 값을
//   고정 보정값(흰색)과 비교해서 비율을 구하고, 그 비율만큼 모든 센서의 보정값을 이번 주행에만 맞춰요.
//   (배터리 전압, 조명, 종이 차이로 센서 값이 전체적으로 오르내린 걸 따라가려고)
//   고정값(2-7 / EEPROM)은 안 바뀌어요. 매 출발마다 고정값에서 다시 계산해요.
const bool  START_SCALE_ON  = true;
const float START_SCALE_MIN = 0.70;   // 비율이 이 범위를 벗어나면 이상한 상황(들림 등)이라 보고 이 끝값으로 자름
const float START_SCALE_MAX = 1.30;
const int   START_WHITE_MAX = 300;    // 고정값 기준 검정도가 이보다 낮은(=확실히 흰) 센서만 비율 계산에 씀 (0~1000)

// ---------------------------------------------------------------------
// 3. 내부 변수
// ---------------------------------------------------------------------
enum Mode : uint8_t { M_NORMAL, M_ARMED, M_SPIN };

// 센서 한 번 읽은 결과
struct Seen {
  bool   found;   // 검정이 하나라도 보임
  int    pos;     // 선 위치 0(맨 왼쪽)~6000(맨 오른쪽), 가운데 3000
  int8_t ext;     // 옆으로 넓어짐: -1 왼쪽, +1 오른쪽, 0 없음, 2 양쪽(출발선)
};

const int CENTER = (NUM_SENSORS - 1) * 1000 / 2;   // 3000

uint16_t calMin[NUM_SENSORS], calMax[NUM_SENSORS];
int  sensorVal[NUM_SENSORS];     // 0(바닥) ~ 1000(선 위)
int  lastPos = CENTER;
int  lastError = 0;
int  errHist[32];            // 지난 오차 기록 (D_SPAN_LOOPS개, 돌아가며 덮어씀)
uint8_t errIdx = 0;

// D 기록을 지금 오차로 채움 (출발, 선 다시 찾음 등에서 D가 튀지 않게)
void setErr(int e) {
  lastError = e;
  for (uint8_t i = 0; i < D_SPAN_LOOPS; i++) errHist[i] = e;
  errIdx = 0;
}
int8_t lDirState = -1, rDirState = -1;
int  lastLeft = 0, lastRight = 0;   // 디버그용

Mode mode = M_NORMAL;
int8_t turnDir = 0;          // 예고된 방향: -1 좌회전, +1 우회전
int8_t spinDir = 1;          // 회전 방향: -1 왼쪽, +1 오른쪽
unsigned long armTime = 0, spinStart = 0, rampStart = 0;
bool rampActive = false;
unsigned long runStart = 0;      // 출발한 시각 (가속 출발용)
bool startRampOn = false;        // true = 출발 가속 중
bool turnStarted = false;    // 예고 중 커브가 시작됐나
uint8_t endLoops = 0;

// 넓어짐 이벤트 추적
int8_t  evSide = 0;          // 지금 넓어져 있는 쪽 (0 = 아님)
uint8_t evLoops = 0;         // 몇 번 연속 넓어져 있었나
int     evStartPos = CENTER; // 넓어지기 시작할 때 선 위치
bool    evIsCorner = false;  // 예고 중 도는 쪽으로 넓어짐 = 마커가 아니라 코너 자체
int     goodPos = CENTER;    // 마지막으로 "보통 선"(넓어짐 없음)일 때의 위치
unsigned long crossUntil = 0; // 이 시각까지는 가로선 근처로 봄
int8_t  pendSide = 0;        // 확인 중인 마커 후보 쪽 (0 = 없음)
uint8_t pendLoops = 0;       // 후보 뒤 선이 이어진 횟수

// ---------------------------------------------------------------------
// 0. PWM 주파수 (12/21 추가): 5·6번 핀(Timer0)을 약 7.8 kHz로
//    16 MHz / 8 / 256 = 7812.5 Hz (기본 분주비 64 = 약 980 Hz)
//    Timer0은 millis()/micros()/delay()도 써서 8배 빨라짐 -> 아래 매크로로 이 파일의 시간 전체를 보정
//    (delayMicroseconds는 Timer0을 안 써서 그대로)
// ---------------------------------------------------------------------
const bool PWM_7K8 = true;                         // false: 기본 약 980 Hz
const unsigned long T0_SCALE = PWM_7K8 ? 8 : 1;
unsigned long msNow() { return millis() / T0_SCALE; }
unsigned long usNow() { return micros() / T0_SCALE; }
void waitMs(unsigned long ms) { delay(ms * T0_SCALE); }
#define millis() msNow()
#define micros() usNow()
#define delay(x) waitMs(x)
// (이 블록은 자료형(Seen, Look) 정의 뒤에 있어야 해요. 파일 맨 위에 두면 아두이노 IDE가 함수 목록을
//  그 앞에 끼워 넣어서 'Seen' does not name a type 컴파일 오류)

// ---------------------------------------------------------------------
// 4. 모터
// ---------------------------------------------------------------------
// speed: -255(뒤) ~ +255(앞)
void driveOne(uint8_t pwmPin, uint8_t dirPin, int speed, bool invert, int8_t &dirState) {
  if (!MOTORS_ON) speed = 0;
  if (invert) speed = -speed;
  speed = constrain(speed, -MAX_SPEED, MAX_SPEED);

  int8_t dir = (speed >= 0) ? 1 : 0;   // 정지는 "앞 방향 + PWM 0"
  if (dir != dirState) {
    analogWrite(pwmPin, 0);
    delayMicroseconds(DEAD_TIME_US);
    digitalWrite(dirPin, dir ? DIR_FORWARD_LEVEL : !DIR_FORWARD_LEVEL);
    dirState = dir;
  }
  int duty = abs(speed);
  bool dirHigh = dir ? (DIR_FORWARD_LEVEL == HIGH) : (DIR_FORWARD_LEVEL == LOW);
  if (DIR_INVERTS_PWM && dirHigh) duty = 255 - duty;
  analogWrite(pwmPin, duty);
}

int prevCmdL = 0, prevCmdR = 0;   // 바로 전에 보낸 바퀴 명령 (변화량 제한용)

// 역회전 제한 + 변화량 제한. 멈춤(0)은 바로
int limitCmd(int target, int &prev) {
  if (target < -MAX_REVERSE) target = -MAX_REVERSE;
  if (target == 0) { prev = 0; return 0; }
  int d = target - prev;
  if (d > MAX_STEP) d = MAX_STEP;
  else if (d < -MAX_STEP) d = -MAX_STEP;
  prev += d;
  return prev;
}

void setMotors(int left, int right) {
  left  = limitCmd(left,  prevCmdL);
  right = limitCmd(right, prevCmdR);
  // 출발 가속: 출발 뒤 START_RAMP_MS 동안 양쪽 출력을 같은 비율(0 -> 1)로 줄여서 보냄
  if (startRampOn) {
    unsigned long t = millis() - runStart;
    if (t >= START_RAMP_MS) startRampOn = false;
    else {
      left  = (int)((long)left  * (long)t / (long)START_RAMP_MS);
      right = (int)((long)right * (long)t / (long)START_RAMP_MS);
    }
  }
  lastLeft = left; lastRight = right;
  driveOne(L_PWM, L_DIR, left,  L_INVERT, lDirState);
  driveOne(R_PWM, R_DIR, right, R_INVERT, rDirState);
}

// PD 결과를 모터로 보낼 때 쓴다. 한쪽이 MAX_SPEED(255)를 넘으면 그냥 자르면 회전이 약해지므로
// 넘친 만큼 반대쪽 바퀴에서 빼서 "양쪽 바퀴 차이"(= 회전 세기)를 그대로 지킨다.
// 예) 기본 230, 보정 150 -> 원래 380/80 -> 자르면 255/80 (차이 175) -> 유지하면 255/-45 (차이 300)
void setMotorsPD(int left, int right) {
  if (KEEP_DIFF) {
    if (left > MAX_SPEED)        { right -= left - MAX_SPEED;   left = MAX_SPEED; }
    else if (left < -MAX_SPEED)  { right += -MAX_SPEED - left;  left = -MAX_SPEED; }
    if (right > MAX_SPEED)       { left -= right - MAX_SPEED;   right = MAX_SPEED; }
    else if (right < -MAX_SPEED) { left += -MAX_SPEED - right;  right = -MAX_SPEED; }
  }
  setMotors(left, right);
}

// PD로 한 번 조향. 오른쪽으로 꺾으려면 왼쪽 바퀴를 빠르게
// 칸별 꺾는 양 (2-1b): 오차 0/1000/2000/3000 -> 0/STEER_1/STEER_2/STEER_3, 사이는 직선으로 이음
int steerP(int error) {
  const int pts[4] = {0, STEER_1, STEER_2, STEER_3};
  int a = abs(error);
  if (a > 3000) a = 3000;
  uint8_t i = a / 1000;
  if (i > 2) i = 2;
  long v = pts[i] + (long)(pts[i + 1] - pts[i]) * (a - i * 1000) / 1000;
  return error < 0 ? -(int)v : (int)v;
}

// table = true: 일반 모드 (STEER_TABLE이 켜져 있으면 KP 대신 칸별 꺾는 양)
void drivePD(int pos, int base, float kp, float kd, bool table) {
  int error = pos - CENTER;
  float p = (table && STEER_TABLE) ? (float)steerP(error) : kp * error;
  int past = errHist[errIdx];          // D_SPAN_MS 전 오차
  float correction = p + kd * (error - past);
  errHist[errIdx] = error;
  errIdx = (errIdx + 1) % D_SPAN_LOOPS;
  lastError = error;
  setMotorsPD(base + (int)correction, base - (int)correction);
}

// ---------------------------------------------------------------------
// 5. 센서
// ---------------------------------------------------------------------
void readSensors() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (!SENSOR_ON[i]) { sensorVal[i] = 0; continue; }   // 꺼 둔 센서 = 항상 흰색
    int raw = analogRead(SENSOR_PINS[i]);
    int range = (int)calMax[i] - (int)calMin[i];
    long v = 0;
    if (range > 0) v = (long)(raw - (int)calMin[i]) * 1000 / range;
    v = constrain(v, 0, 1000);
    if (!LINE_READS_HIGH) v = 1000 - v;
    sensorVal[i] = (int)v;
  }
  // 12/21: 꺼 둔 센서가 가운데 쪽이면 양옆 평균으로 채움.
  //  0(흰색)으로 두면 선이 그 자리를 지날 때 검정 묶음이 둘로 끊겨서
  //  "선이 아님"(출발 안 함) 또는 엉뚱한 넓어짐(가짜 마커)으로 보일 수 있어요.
  for (uint8_t i = 1; i + 1 < NUM_SENSORS; i++)
    if (!SENSOR_ON[i] && SENSOR_ON[i - 1] && SENSOR_ON[i + 1])
      sensorVal[i] = (sensorVal[i - 1] + sensorVal[i + 1]) / 2;
}

// from~to 센서만으로 가중평균 위치
int weightedPos(int8_t from, int8_t to) {
  if (from < 0) from = 0;
  if (to > (int8_t)NUM_SENSORS - 1) to = NUM_SENSORS - 1;
  long weighted = 0, sum = 0;
  for (int8_t i = from; i <= to; i++) {
    int v = sensorVal[i];
    if (v > 50) { weighted += (long)v * i * 1000; sum += v; }
  }
  if (sum == 0) return lastPos;
  return (int)(weighted / sum);
}

// 센서를 읽고, 진짜 선 위치와 "옆으로 넓어짐"을 판단
//  - 연속된 검정 센서 묶음 중 지난 위치에 가장 가까운 묶음 = 따라가는 선
//  - 묶음이 보통 선보다 넓으면, 넓어진 쪽을 빼고 반대쪽 끝만으로 위치 계산
//    (마커 가지에 끌려가지 않게)
Seen analyze() {
  Seen s;
  s.found = false; s.pos = lastPos; s.ext = 0;
  readSensors();

  int8_t ref = (lastPos + 500) / 1000;   // 지난 위치에 해당하는 센서 번호
  int8_t bestA = -1, bestB = -1, bestDist = 127;
  int8_t i = 0;
  while (i < (int8_t)NUM_SENSORS) {
    if (sensorVal[i] > DARK_TH) {
      int8_t a = i;
      while (i < (int8_t)NUM_SENSORS && sensorVal[i] > DARK_TH) i++;
      int8_t b = i - 1;
      int8_t dist = (ref < a) ? (a - ref) : (ref > b) ? (ref - b) : 0;
      if (dist < bestDist) { bestDist = dist; bestA = a; bestB = b; }
    } else {
      i++;
    }
  }
  if (bestA < 0) return s;   // 선 없음 (lastPos는 그대로 유지)

  s.found = true;
  int8_t width = bestB - bestA + 1;
  if (width <= (int8_t)LINE_MAX_WIDTH) {
    s.pos = weightedPos(bestA - 1, bestB + 1);
  } else {
    int8_t leftExtra  = ref - bestA;   // 지난 위치보다 왼쪽으로 몇 칸 더 검정인가
    int8_t rightExtra = bestB - ref;
    if ((bestA == 0 && bestB == (int8_t)NUM_SENSORS - 1) ||
        (leftExtra >= (int8_t)LINE_MAX_WIDTH && rightExtra >= (int8_t)LINE_MAX_WIDTH)) {
      s.ext = 2;                 // 양쪽 다 넓음 = 가로선(출발선): 위치 유지 -> 직진
      s.pos = lastPos;
    } else if (rightExtra > leftExtra) {
      s.ext = 1;                 // 오른쪽으로 넓어짐 -> 선은 묶음의 왼쪽 끝
      s.pos = weightedPos(bestA - 1, bestA + LINE_MAX_WIDTH - 1);
    } else if (leftExtra > rightExtra) {
      s.ext = -1;                // 왼쪽으로 넓어짐 -> 선은 묶음의 오른쪽 끝
      s.pos = weightedPos(bestB - LINE_MAX_WIDTH + 1, bestB + 1);
    } else {
      s.pos = weightedPos(bestA - 1, bestB + 1);   // 양쪽 똑같이 넓음 = 비스듬한 선
    }
  }
  // 가로선에 들어가고 나오는 동안은 비스듬히 걸쳐서 이상한 위치가 나와요.
  // 그동안은 가로선 전에 본 "보통 선" 위치를 유지 (잘못된 위치를 붙잡지 않게)
  unsigned long ms = millis();
  if (s.ext == 2) crossUntil = ms + CROSS_IGNORE_MS;
  // "깨끗한" 읽기(선 묶음 말고 다른 검정 센서가 없음)일 때만 기억.
  // 교차로에 천천히 들어가면 센서들이 서서히 어두워지면서 한순간 엉뚱한 위치가 나오는데,
  // 그걸 기억했다가 교차로 내내 붙잡으면 옆길로 꺾여 버려요.
  uint8_t darkCount = 0;
  for (uint8_t j = 0; j < NUM_SENSORS; j++) if (sensorVal[j] > DARK_TH) darkCount++;
  if (s.ext == 0) { if (darkCount == width) goodPos = s.pos; }
  // 넓어졌는데 위치가 직전보다 1000 넘게 튀면: 마커가 아니라 가로선/교차로를 비스듬히 걸친 것 -> 직전 위치 유지
  else if (s.ext == 2 || (long)(crossUntil - ms) > 0 || abs(s.pos - goodPos) > 1000) s.pos = goodPos;
  lastPos = s.pos;
  return s;
}

// ---------------------------------------------------------------------
// 6. 상태 바꾸기
// ---------------------------------------------------------------------
void logEvent(const __FlashStringHelper *msg, int8_t dir) {
  if (!DEBUG_PRINT) return;
  Serial.print(millis()); Serial.print(F(" ms  "));
  Serial.print(msg);
  if (dir > 0) Serial.println(F(" (오른쪽)"));
  else if (dir < 0) Serial.println(F(" (왼쪽)"));
  else Serial.println();
}

void updateLed() {
  if (LED_PIN != 255) digitalWrite(LED_PIN, mode == M_NORMAL ? LOW : HIGH);
}

void arm(int8_t dir, unsigned long ms) {
  mode = M_ARMED;
  turnDir = dir;
  armTime = ms;
  turnStarted = false;
  endLoops = 0;
  logEvent(F("[예고] 곧 급커브"), dir);
  updateLed();
}

bool spinArc = false;   // true = 곡선 주행(마커 뒤), false = 제자리 회전
unsigned long backUntil = 0;   // 이 시각까지는 회전 대신 뒤로 (LOST_BACK_MS)

void startSpin(int8_t dir, unsigned long ms, bool arc) {
  mode = M_SPIN;
  spinDir = dir;
  spinArc = arc;
  spinStart = ms;
  backUntil = arc ? ms : ms + LOST_BACK_MS;   // 예고 없이 놓쳤을 때만 먼저 뒤로
  if (arc) logEvent(F("[곡선] 마커 뒤 선 잃음, 곡선으로 돎"), dir);
  else     logEvent(F("[회전] 선 잃음, 회전"), dir);
  updateLed();
}

// 회전 중 모터: 곡선이면 바깥 바퀴 ARC_OUTER + 안쪽 ARC_INNER (둘 다 앞으로), 아니면 제자리 회전
void spinMotors(unsigned long ms) {
  if (!spinArc && (long)(backUntil - ms) > 0) {   // 먼저 뒤로 (센서를 코너 위로)
    setMotors(-LOST_BACK_SPEED, -LOST_BACK_SPEED);
    return;
  }
  if (spinArc) {
    if (spinDir > 0) setMotors(ARC_OUTER, ARC_INNER);   // 우회전: 왼쪽 바퀴가 바깥
    else             setMotors(ARC_INNER, ARC_OUTER);   // 좌회전: 오른쪽 바퀴가 바깥
  } else {
    setMotors(spinDir * SPIN_SPEED, -spinDir * SPIN_SPEED);
  }
}

void backToNormal(unsigned long ms, const __FlashStringHelper *why) {
  mode = M_NORMAL;
  rampStart = ms;
  rampActive = true;
  logEvent(why, 0);
  updateLed();
}

// 급커브 뒤에는 SHARP_SPEED에서 BASE_SPEED로 천천히 회복
int currentBaseSpeed(unsigned long ms) {
  if (!rampActive) return BASE_SPEED;
  unsigned long t = ms - rampStart;
  if (t >= RAMP_MS) { rampActive = false; return BASE_SPEED; }
  return SHARP_SPEED + (int)((long)(BASE_SPEED - SHARP_SPEED) * (long)t / (long)RAMP_MS);
}

// ---------------------------------------------------------------------
// 7. 보정 / 시작
// ---------------------------------------------------------------------
void calibrate() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = 1023; calMax[i] = 0; }

  unsigned long t0 = millis();
  const unsigned long dur = 3000;
  while (millis() - t0 < dur) {
    if (!CALIBRATE_BY_HAND) {
      // 오른쪽 -> 왼쪽 -> 왼쪽 -> 오른쪽 (0.75초 한 사이클, 제자리로 돌아옴)
      unsigned long t = millis() - t0;
      uint8_t phase = (t / 188) % 4;
      int sp = (phase == 0 || phase == 3) ? CAL_SPEED : -CAL_SPEED;
      setMotors(sp, -sp);
    }
    for (uint8_t i = 0; i < NUM_SENSORS; i++) {
      uint16_t raw = analogRead(SENSOR_PINS[i]);
      if (raw < calMin[i]) calMin[i] = raw;
      if (raw > calMax[i]) calMax[i] = raw;
    }
  }
  setMotors(0, 0);

  Serial.println(F("보정 결과 (min / max):"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(i); Serial.print(F(": "));
    Serial.print(calMin[i]); Serial.print(F(" / ")); Serial.print(calMax[i]);
    if (calMax[i] - calMin[i] < 100) Serial.print(F("   <- 차이가 너무 작아요! 센서/높이 확인"));
    Serial.println();
  }
}

// ---- 보정값 저장 (EEPROM: 전원을 꺼도 남는 작은 저장 공간) ----
const uint16_t CAL_MAGIC = 0xCA1B;   // "저장된 보정값이 맞다"는 표시
struct CalData { uint16_t magic; uint8_t n; uint16_t mn[NUM_SENSORS]; uint16_t mx[NUM_SENSORS]; };

void printCal() {
  Serial.println(F("지금 보정값 (min / max):"));
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    Serial.print(i); Serial.print(F(": "));
    Serial.print(calMin[i]); Serial.print(F(" / ")); Serial.println(calMax[i]);
  }
}

void saveCal() {
  CalData d;
  d.magic = CAL_MAGIC;
  d.n = NUM_SENSORS;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { d.mn[i] = calMin[i]; d.mx[i] = calMax[i]; }
  EEPROM.put(0, d);
  Serial.println(F("보정값을 EEPROM에 저장했어요 (전원을 꺼도 남아요)."));
}

bool loadCal() {
  CalData d;
  EEPROM.get(0, d);
  if (d.magic != CAL_MAGIC || d.n != NUM_SENSORS) return false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) if (SENSOR_ON[i] && d.mx[i] < d.mn[i] + 50) return false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = d.mn[i]; calMax[i] = d.mx[i]; }
  return true;
}

// 2-7의 코드 보정값을 씀. 값이 이상하면(차이 50 미만인 켜진 센서) false
bool useCodeCal() {
  if (!CODE_CAL_READY) return false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++)
    if (SENSOR_ON[i] && CODE_CAL_MAX[i] < CODE_CAL_MIN[i] + 50) return false;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = CODE_CAL_MIN[i]; calMax[i] = CODE_CAL_MAX[i]; }
  return true;
}

void useDefaultCal() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = DEFAULT_CAL_MIN; calMax[i] = DEFAULT_CAL_MAX; }
}

// ---- 출발 직전 흰색 비율 보정 (2-8) ----
uint16_t baseMin[NUM_SENSORS], baseMax[NUM_SENSORS];   // 고정 보정값 (이 값은 안 바뀜)
float startScale = 1.0;

void saveBase() {   // 지금 보정값을 "고정값"으로 기억
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { baseMin[i] = calMin[i]; baseMax[i] = calMax[i]; }
}

void applyStartScale() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = baseMin[i]; calMax[i] = baseMax[i]; }   // 고정값에서 시작
  startScale = 1.0;
  if (!START_SCALE_ON) return;

  long sum[NUM_SENSORS];
  for (uint8_t i = 0; i < NUM_SENSORS; i++) sum[i] = 0;
  for (uint8_t k = 0; k < 8; k++) {
    for (uint8_t i = 0; i < NUM_SENSORS; i++) sum[i] += analogRead(SENSOR_PINS[i]);
    delay(2);
  }
  float r[NUM_SENSORS];
  uint8_t n = 0;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (!SENSOR_ON[i]) continue;
    int avg = sum[i] / 8;
    int range = (int)baseMax[i] - (int)baseMin[i];
    if (range <= 0 || baseMax[i] == 0) continue;
    long v = (long)(avg - (int)baseMin[i]) * 1000 / range;   // 0 = 검정 쪽, 1000 = 흰색 쪽
    v = constrain(v, 0, 1000);
    long darkness = LINE_READS_HIGH ? v : 1000 - v;
    if (darkness < START_WHITE_MAX) r[n++] = (float)avg / (float)baseMax[i];   // 확실히 흰 센서만
  }
  if (n < 2) {
    Serial.println(F("[출발 보정] 흰 바닥을 보는 센서가 2개 미만이라 고정값 그대로"));
    return;
  }
  // 가운데값(중앙값) 사용 -> 센서 하나가 튀어도 영향 적음
  for (uint8_t a = 0; a < n; a++)
    for (uint8_t b = a + 1; b < n; b++)
      if (r[b] < r[a]) { float t = r[a]; r[a] = r[b]; r[b] = t; }
  float s = (n % 2) ? r[n / 2] : (r[n / 2 - 1] + r[n / 2]) / 2.0;
  s = constrain(s, START_SCALE_MIN, START_SCALE_MAX);
  startScale = s;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    calMin[i] = (uint16_t)constrain((long)(baseMin[i] * s + 0.5), 0L, 1023L);
    calMax[i] = (uint16_t)constrain((long)(baseMax[i] * s + 0.5), 0L, 1023L);
  }
  Serial.print(F("[출발 보정] 흰색 비율 ")); Serial.print(s, 2);
  Serial.print(F(" (흰 센서 ")); Serial.print(n); Serial.println(F("개 기준) -> 이번 주행만 적용"));
}

// ---- 출발 대기 ----
bool started = false;        // false = 대기 (모터 정지)
bool gateArmed = false;      // 종이 확인됨 / 카운트다운 중
unsigned long paperSince = 0, lineSince = 0, otherSince = 0;
unsigned long lastBlink = 0;
bool blinkOn = false;

// 대기 중 센서가 보는 것: 전부 흰색 / 선(붙은 검정 1~3개) / 전부 검정 / 그 밖
Look look() {
  uint8_t dark = 0;
  int8_t first = -1, last = -1;
  for (uint8_t i = 0; i < NUM_SENSORS; i++) {
    if (sensorVal[i] > START_DARK_TH) { dark++; if (first < 0) first = i; last = i; }
  }
  if (dark == 0) return SEE_WHITE;
  if (dark == NUM_SENSORS) return SEE_DARK;
  if (dark <= START_LINE_MAX && (uint8_t)(last - first + 1) == dark) return SEE_LINE;
  return SEE_OTHER;
}

void gateReset() { gateArmed = false; paperSince = lineSince = otherSince = 0; }

// 출발 조건이 아닌 게 보일 때: 잠깐(종이를 빼는 중 등)은 봐주고, 오래가면 처음부터
void gateOther(unsigned long ms) {
  paperSince = 0;
  if (!otherSince) otherSince = ms;
  if (ms - otherSince >= OTHER_RESET_MS && (gateArmed || lineSince)) {
    Serial.println(START_MODE == START_PAPER ? F("[대기] 준비 취소 -> 다시 종이 위에 올려 주세요")
                                             : F("[대기] 카운트다운 취소 (선이 안 보이거나 들어올림)"));
    gateReset();
  }
}

// 대기 중 2 ms마다 부름. 출발할 때가 되면 true
bool gateUpdate(unsigned long ms) {
  Look k = look();
  if (START_MODE == START_PAPER) {
    Look paper = (PAPER_COLOR == PAPER_WHITE) ? SEE_WHITE : SEE_DARK;
    if (k == paper) {
      otherSince = 0; lineSince = 0;
      if (!paperSince) paperSince = ms;
      if (!gateArmed && ms - paperSince >= PAPER_ARM_MS) {
        gateArmed = true;
        Serial.println(F("[대기] 종이 확인 -> 준비 완료. 종이를 빼면 출발해요"));
      }
      return false;
    }
    if (k == SEE_LINE && gateArmed) {
      otherSince = 0; paperSince = 0;
      if (!lineSince) lineSince = ms;
      return ms - lineSince >= PAPER_LINE_MS;
    }
    lineSince = 0;
    gateOther(ms);
    return false;
  }
  // START_AUTO: 선 위에 가만히 두면 AUTO_DELAY_MS 뒤 출발 (전부 흰색 = 책상 위면 절대 안 감)
  if (k == SEE_LINE) {
    otherSince = 0;
    if (!lineSince) {
      lineSince = ms;
      gateArmed = true;
      Serial.print(F("[대기] 선 확인 -> "));
      Serial.print(AUTO_DELAY_MS / 1000.0, 1);
      Serial.println(F("초 뒤 출발 (손 떼세요)"));
    }
    return ms - lineSince >= AUTO_DELAY_MS;
  }
  gateOther(ms);
  return false;
}

// 대기 중 LED: 천천히 깜빡 = 기다리는 중, 빠르게 깜빡 = 준비 완료 / 카운트다운
void gateLed(unsigned long ms) {
  if (LED_PIN == 255) return;
  unsigned long period = gateArmed ? 100 : 500;
  if (ms - lastBlink >= period) { lastBlink = ms; blinkOn = !blinkOn; digitalWrite(LED_PIN, blinkOn ? HIGH : LOW); }
}

void printLook() {
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { Serial.print(sensorVal[i]); Serial.print('\t'); }
  Look k = look();
  if (k == SEE_WHITE)     Serial.println(F("-> 전부 흰색"));
  else if (k == SEE_LINE) Serial.println(F("-> 선"));
  else if (k == SEE_DARK) Serial.println(F("-> 전부 검정"));
  else                    Serial.println(F("-> 그 밖"));
}

// 대기 중 시리얼 명령: c = 보정해서 저장, p = 보정값 보기, s = 센서 보기
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'c') {
      Serial.println(CALIBRATE_BY_HAND ? F("[보정] 1초 뒤 시작. 3초 동안 로봇을 손으로 선 위로 좌우로 밀어 주세요")
                                       : F("[보정] 1초 뒤 3초 동안 제자리에서 좌우로 돌아요. 선 가운데에 올려 두세요"));
      delay(1000);
      calibrate();
      saveCal();
      saveBase();
      if (CODE_CAL_READY) Serial.println(F("  (지금은 이 값으로 달려요. 다만 다시 켜면 코드(2-7)에 넣은 값을 써요)"));
      gateReset();
    } else if (c == 'p') {
      printCal();
    } else if (c == 's') {
      readSensors();
      printLook();
    }
  }
}

void beginRun() {
  applyStartScale();   // 2-8: 지금 흰색 비율로 이번 주행 보정값 맞춤
  readSensors();
  lastPos = weightedPos(0, NUM_SENSORS - 1);
  goodPos = lastPos;
  setErr(0);
  mode = M_NORMAL;
  rampActive = false;
  evSide = 0; evLoops = 0; evIsCorner = false;
  pendSide = 0; pendLoops = 0;
  crossUntil = 0;
  gateReset();
  started = true;
  runStart = millis();
  startRampOn = (START_RAMP_MS > 0);   // 0에서 천천히 가속
  updateLed();
  Serial.println(F("출발!"));
}

void endRun(const __FlashStringHelper *why) {
  startRampOn = false;
  setMotors(0, 0);
  for (uint8_t i = 0; i < NUM_SENSORS; i++) { calMin[i] = baseMin[i]; calMax[i] = baseMax[i]; }   // 대기 중엔 고정 보정값으로 되돌림
  started = false;
  gateReset();
  Serial.println(why);
}

void setup() {
  if (PWM_7K8) TCCR0B = (TCCR0B & 0b11111000) | 0b010;   // Timer0 분주비 8 -> 5·6번 핀 약 7.8 kHz
  pinMode(L_PWM, OUTPUT); pinMode(L_DIR, OUTPUT);
  pinMode(R_PWM, OUTPUT); pinMode(R_DIR, OUTPUT);
  analogWrite(L_PWM, 0);  analogWrite(R_PWM, 0);
  setMotors(0, 0);
  if (LED_PIN != 255) pinMode(LED_PIN, OUTPUT);

  Serial.begin(57600);   // 115200은 16MHz에서 오차(약 2%)가 커서 글자가 가끔 빠졌음 -> 57600 (12/20)
  Serial.println(F("라인트레이서(마커 버전). 모터는 출발 신호 전까지 안 돌아요."));
  if (useCodeCal()) {
    Serial.println(F("코드(2-7)에 넣은 보정값을 써요."));
  } else if (loadCal()) {
    if (CODE_CAL_READY) Serial.println(F("!! 코드(2-7) 보정값에 차이 50 미만인 센서가 있어서 대신 EEPROM 값을 써요."));
    Serial.println(F("저장된 보정값(EEPROM)을 불러왔어요."));
  } else {
    useDefaultCal();
    Serial.println(F("!! 저장된 보정값이 없어서 기본값을 써요. 트랙 위에서 'c'로 보정하세요."));
  }
  printCal();
  saveBase();   // 고정 보정값 기억 (출발 보정은 이 값에서 계산)
  if (START_MODE == START_PAPER) Serial.println(F("출발: 종이 위에 올려 두고, 종이를 빼면 출발"));
  else { Serial.print(F("출발: 선 위에 가만히 두면 ")); Serial.print(AUTO_DELAY_MS / 1000.0, 1); Serial.println(F("초 뒤 출발")); }
  Serial.println(F("명령: c = 보정해서 저장, p = 보정값 보기, s = 센서 보기"));
  started = false;
  gateReset();
}

// ---------------------------------------------------------------------
// 8. 주행 (2 ms마다 한 번)
// ---------------------------------------------------------------------
void loop() {
  static unsigned long lastLoop = 0;
  unsigned long now = micros();
  if (now - lastLoop < LOOP_US) return;
  lastLoop = now;
  unsigned long ms = millis();

  // ---- 출발 전: 모터 정지, 출발 신호만 기다림 ----
  if (!started) {
    setMotors(0, 0);
    handleSerial();
    readSensors();
    gateLed(ms);
    if (gateUpdate(ms)) beginRun();
    return;
  }

  Seen s = analyze();

  // ---- (A) 넓어짐 이벤트 추적 -> 마커인지 코너인지 판정 ----
  //  마커: 넓어졌다가 끝났는데 가운데 선이 그대로 있음
  //  코너: 넓어진 채로 가운데 선까지 사라짐
  //  (넓어지기 "시작"이 아니라 "끝"에서 판정해야 코너를 마커로 착각하지 않아요)
  int8_t markerSide = 0;   // 이번 루프에 확인된 마커 쪽
  int8_t cornerHint = 0;   // 넓어진 채로 선이 사라졌으면 그쪽 = 코너 방향
  // 마커 후보 확인: 몇 번 더 선이 이어져야 진짜 마커. 그 사이 선이 사라지면 코너였음
  if (pendSide != 0) {
    if (!s.found) {
      cornerHint = pendSide;
      pendSide = 0;
    } else if (s.ext == 0) {
      if (++pendLoops >= MARKER_CONFIRM_LOOPS) {
        markerSide = pendSide;
        pendSide = 0;
        logEvent(F("마커 확인"), markerSide);
      }
    } else {
      pendSide = 0;          // 다시 넓어짐 -> 후보 취소
    }
  }
  if ((long)(crossUntil - ms) > 0) {
    evSide = 0; evLoops = 0; evIsCorner = false;   // 가로선 근처: 마커 판정 안 함
  } else if (s.found && (s.ext == -1 || s.ext == 1)) {
    if (evSide == s.ext) {
      if (evLoops < 255) evLoops++;
    } else {
      evSide = s.ext;
      evLoops = 1;
      evStartPos = s.pos;
      // 예고 중에 도는 쪽으로 넓어지는 건 코너 자체 (마커 아님)
      evIsCorner = (mode == M_ARMED && s.ext == turnDir);
    }
  } else if (evSide != 0) {
    if (!s.found) {
      cornerHint = evSide;
    } else if (!evIsCorner && s.ext == 0 && evLoops >= MARKER_MIN_LOOPS &&
               abs(s.pos - evStartPos) <= 1000) {
      if (MARKER_CONFIRM_LOOPS > 0) {
        pendSide = evSide;   // 바로 인정하지 않고 후보로 (위에서 확인)
        pendLoops = 0;
      } else {
        markerSide = evSide;
        logEvent(F("마커 확인"), markerSide);
      }
    }
    evSide = 0;
    evLoops = 0;
    evIsCorner = false;
  }

  // ---- (B) 상태 기계 ----
  switch (mode) {

    case M_NORMAL: {
      if (!s.found) {
        // 센서 증거: 넓어진 쪽 > 마지막으로 본 쪽
        int8_t dir = cornerHint != 0 ? cornerHint : (lastPos >= CENTER ? 1 : -1);
        startSpin(dir, ms, false);
        spinMotors(ms);
        break;
      }
      if (USE_MARKERS && markerSide != 0) {
        arm(-markerSide, ms);   // 마커 반대쪽으로 돌 예정
        drivePD(s.pos, SHARP_SPEED, SHARP_KP, SHARP_KD, false);
        break;
      }
      drivePD(s.pos, currentBaseSpeed(ms), KP, KD, true);
      break;
    }

    case M_ARMED: {
      if (!s.found) {
        // 선이 사라짐: 센서 증거가 있으면 그걸 믿고, 없을 때만 예고 방향
        // (마커 없는 함정 코너에서 지난 예고를 믿고 반대로 도는 것 방지)
        int8_t dir = turnDir;
        int lastErr = lastPos - CENTER;
        if (cornerHint != 0) dir = cornerHint;
        else if (lastErr >  SIDE_TRUST_ERR) dir = 1;
        else if (lastErr < -SIDE_TRUST_ERR) dir = -1;
        startSpin(dir, ms, ARC_AFTER_MARKER);   // 마커 뒤 끊김 = 코너 -> 곡선 주행
        spinMotors(ms);
        break;
      }
      if (markerSide != 0) {
        arm(-markerSide, ms);   // 새 마커 -> 예고 갱신 (타이머도 다시)
      }

      int err = s.pos - CENTER;
      // 1단계: 예고 방향으로 오차가 벌어지거나, 그쪽으로 넓어지면 커브 시작
      if (turnDir * err > TURN_START_ERR || s.ext == turnDir) turnStarted = true;
      // 2단계: 커브 시작 뒤 오차가 가운데로 돌아와 유지되면 커브 완료
      if (turnStarted && abs(err) < TURN_END_ERR) {
        if (endLoops < 255) endLoops++;
      } else {
        endLoops = 0;
      }

      if (endLoops >= TURN_END_LOOPS) {
        backToNormal(ms, F("[일반] 커브 완료"));
        drivePD(s.pos, currentBaseSpeed(ms), KP, KD, true);
        break;
      }
      if (ms - armTime > SHARP_TIMEOUT_MS) {
        backToNormal(ms, F("[일반] 예고 시간 초과"));
        drivePD(s.pos, currentBaseSpeed(ms), KP, KD, true);
        break;
      }

      if (BRAKE_MS > 0 && ms - armTime < BRAKE_MS) {
        setMotors(-BRAKE_SPEED, -BRAKE_SPEED);   // 짧게 역방향 = 감속
        setErr(err);
      } else {
        drivePD(s.pos, SHARP_SPEED, SHARP_KP, SHARP_KD, false);
      }
      break;
    }

    case M_SPIN: {
      if (s.found) {
        setErr(s.pos - CENTER);   // D가 튀지 않게
        backToNormal(ms, F("[일반] 선 다시 찾음"));
        drivePD(s.pos, currentBaseSpeed(ms), KP, KD, true);
        break;
      }
      if (ms - spinStart > (spinArc ? ARC_STOP_MS : SPIN_STOP_MS)) {   // 너무 오래 못 찾음 -> 정지하고 다시 대기
        endRun(F("[정지] 선을 못 찾음 -> 다시 대기 (다시 출발하려면 출발 신호부터)"));
        return;
      }
      spinMotors(ms);
      break;
    }
  }

  // ---- (C) 디버그 출력 ----
  if (DEBUG_PRINT) {
    static unsigned long lastPrint = 0;
    if (ms - lastPrint > 100) {
      lastPrint = ms;
      for (uint8_t i = 0; i < NUM_SENSORS; i++) { Serial.print(sensorVal[i]); Serial.print('\t'); }
      Serial.print(F("pos=")); Serial.print(s.pos);
      Serial.print(F(" ext=")); Serial.print((int)s.ext);   // int8_t는 글자로 찍혀서 int로
      Serial.print(F(" mode="));
      if (mode == M_NORMAL)     Serial.print(F("일반"));
      else if (mode == M_ARMED) Serial.print(F("예고"));
      else                      Serial.print(F("회전"));
      Serial.print(F(" L=")); Serial.print(lastLeft);
      Serial.print(F(" R=")); Serial.println(lastRight);
    }
  }
}
