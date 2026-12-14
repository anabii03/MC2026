/* 인터럽트 핸들러를 위한 헤더 파일 */
/*인터럽트가 필요한 모듈(sound, LR_motor, serial, interrupt, main)에서만 포함하는 전용 헤더*/
#include <avr/interrupt.h>
#include "link.h"

// 인터럽트 채터링 보호 시간 상수
const unsigned long SW3_DEBOUNCE_MS = 20UL;      // 스위치 3(D4, PCINT20) 채터링 보호 시간 (20ms)
const unsigned long MOTOR_SW_DEBOUNCE_MS = 50UL; // 스위치 1·2(D2·D3, INT0·INT1) 채터링 무시 시간 (50ms)
const unsigned long SW4_DEBOUNCE_MS = 50UL;      // 스위치 4(D10, PCINT2) 채터링 무시 시간 (50ms)

// 모터 회전 방향 요청 코드 (interrupt.cpp와 LR_motor.cpp 공용)
const int MOTOR_DIR_NONE = 0;                    // 요청 없음 / 정지
const int MOTOR_DIR_CW = 1;                      // 정회전 (시계 방향)
const int MOTOR_DIR_CCW = 2;                     // 역회전 (반시계 방향)

// sound.cpp <-> interrupt.cpp 공유 인터럽트 변수 (실체는 source/interrupt.cpp에 정의)
extern volatile uint8_t g_buzzer_duty_ticks;     // Timer2 ISR이 참조하는 현재 부저 듀티 틱 (0 ~ 71)
extern volatile uint8_t g_current_duty;          // 현재 목표 음량 듀티 틱
extern volatile bool g_sound_enabled;            // 스위치 3 눌림 유지 여부 (true일 때 부저 출력)
extern volatile unsigned long g_sw3_pressed_ms;  // 스위치 3이 처음 눌린 시각
extern volatile bool g_sw3_release_pending;      // 누름 직후 20ms 이내 뗌 신호 보류 플래그

// LR_motor.cpp <-> interrupt.cpp 공유 인터럽트 변수 (실체는 source/interrupt.cpp에 정의)
extern volatile int g_motor_req_dir;             // INT0/INT1 ISR에서 접수한 최신 회전 방향 요청
extern volatile unsigned long g_motor_sw1_last_ms; // 스위치 1 마지막 유효 눌림 시각
extern volatile unsigned long g_motor_sw2_last_ms; // 스위치 2 마지막 유효 눌림 시각

// serial.cpp <-> interrupt.cpp 공유 인터럽트 변수 (실체는 source/interrupt.cpp에 정의)
extern volatile bool g_sw4_toggle_req;           // 스위치 4(D10, PCINT2) 눌림 감지 플래그
extern volatile unsigned long g_sw4_last_ms;     // 스위치 4 마지막 유효 눌림 시각
extern volatile uint8_t g_sw4_prev_state;        // 스위치 4 직전 PINB2 비트 상태 (하강 엣지 판별용)

// interrupt.cpp 초기화 함수 (setup()에서 각 모듈 *_init() 완료 후 마지막에 호출)
void interrupt_init();

// sound.cpp 내부 구현 함수 (ISR(PCINT2_vect)에서 스위치 3 눌림 즉시 부저를 켜기 위해 선언)
void buzzer_apply_duty_locked(uint8_t duty);