/*인터럽트 핸들러 소스 파일*/

/*
 * interrupt.cpp - 프로젝트 내 모든 하드웨어 인터럽트(ISR) 및 인터럽트 활성화 전용 소스
 *
 * 담당 인터럽트 목록 (충돌 없음)
 *   1) TIMER2_COMPA_vect / TIMER2_COMPB_vect : 부저(A2 = PC2) 440Hz 음량(듀티비) 파형 출력
 *   2) PCINT2_vect (PCINT20 = D4 = PD4)      : 스위치 3 눌림 감지 시 즉시 부저 출력 ON/OFF
 *   3) PCINT0_vect (PCINT2  = D10 = PB2)     : 스위치 4 눌림 감지 시 볼륨 입력 모드 전환(ADC <-> Serial)
 *   4) INT0 (D2 = PIN_SW1)                   : 스위치 1 하강 엣지 감지 시 모터 정회전(CW) 요청
 *   5) INT1 (D3 = PIN_SW2)                   : 스위치 2 하강 엣지 감지 시 모터 역회전(CCW) 요청
 *  - 스위치 1/2(D2/D3) 인터럽트는 LR_motor.cpp에서 attachInterrupt()로 연결
 */

#include "../header/interrupt.h"

// sound.cpp <-> interrupt.cpp 공유 변수 실체 정의
volatile uint8_t g_buzzer_duty_ticks = 0;
volatile uint8_t g_current_duty = 0;
volatile bool g_sound_enabled = false;
volatile unsigned long g_sw3_pressed_ms = 0UL;
volatile bool g_sw3_release_pending = false;

// LR_motor.cpp <-> interrupt.cpp 공유 변수 실체 정의
volatile int g_motor_req_dir = MOTOR_DIR_NONE;
volatile unsigned long g_motor_sw1_last_ms = 0UL;
volatile unsigned long g_motor_sw2_last_ms = 0UL;

// serial.cpp <-> interrupt.cpp 공유 변수 실체 정의
volatile bool g_sw4_toggle_req = false;
volatile unsigned long g_sw4_last_ms = 0UL;
volatile uint8_t g_sw4_prev_state = (uint8_t)(1 << PINB2);

// Timer2 비교 일치 A ISR: 440Hz 매 주기 시작 시 부저 핀(A2 = PC2)을 HIGH로 전환
ISR(TIMER2_COMPA_vect)
{
    uint8_t duty = g_buzzer_duty_ticks;
    OCR2B = duty; // 이번 주기에 LOW로 떨어질 시점(음량) 반영

    // 다른 인터럽트 지연으로 TCNT2가 이미 duty를 지나지 않았을 때만 HIGH 출력
    if (duty > 0 && TCNT2 < duty)
    {
        PORTC |= (1 << PORTC2);
    }
    else
    {
        PORTC &= ~(1 << PORTC2);
    }
}

// Timer2 비교 일치 B ISR: 설정한 듀티 시간이 지나면 부저 핀(A2 = PC2)을 LOW로 전환
ISR(TIMER2_COMPB_vect)
{
    PORTC &= ~(1 << PORTC2);
}

// 스위치 3(PIN_SW3 = D4 = PD4 = PCINT20) 핀 변화 인터럽트 ISR
// 다른 작업(초음파 pulseIn, DHT22 측정 등) 도중에도 눌리는 순간 즉시 부저 제어
ISR(PCINT2_vect)
{
    unsigned long now_ms = millis();
    bool is_pressed = ((PIND & (1 << PIND4)) == 0); // INPUT_PULLUP: LOW일 때 눌림

    if (is_pressed)
    {
        // 눌림 신호가 들어오면 보류 중이던 뗌 처리 취소
        g_sw3_release_pending = false;

        if (!g_sound_enabled)
        {
            g_sw3_pressed_ms = now_ms;
            g_sound_enabled = true;
            buzzer_apply_duty_locked(g_current_duty);
        }
    }
    else
    {
        if (g_sound_enabled)
        {
            // 누른 뒤 20ms가 지난 상태의 뗌이면 즉시 무음 전환
            if (now_ms - g_sw3_pressed_ms >= SW3_DEBOUNCE_MS)
            {
                g_sw3_release_pending = false;
                g_sound_enabled = false;
                buzzer_apply_duty_locked(0);
            }
            else
            {
                // 누른 직후 20ms 이내의 HIGH는 접점 채터링일 수 있으므로 보류 후 sound_update()에서 확정
                g_sw3_release_pending = true;
            }
        }
    }
}

// 스위치 4(PIN_SW4 = D10 = PB2 = PCINT2) 핀 변화 인터럽트 ISR
// 눌림(HIGH -> LOW 하강 엣지) 감지 시 볼륨 입력 모드 전환(ADC <-> Serial) 요청 등록
ISR(PCINT0_vect)
{
    unsigned long now_ms = millis();
    uint8_t now_state = (uint8_t)(PINB & (1 << PINB2));
    bool fell = (g_sw4_prev_state != 0) && (now_state == 0);
    g_sw4_prev_state = now_state;

    // 50ms 이내 반복 트리거는 접점 채터링으로 간주하고 무시
    if (fell && (now_ms - g_sw4_last_ms >= SW4_DEBOUNCE_MS))
    {
        g_sw4_last_ms = now_ms;
        g_sw4_toggle_req = true;
    }
}

// 스위치 1(D2 = INT0) 하강 엣지 ISR: 모터 정회전(CW) 3초 요청 등록
void motor_sw1_isr()
{
    unsigned long now_ms = millis();

    // 50ms 이내 반복 트리거는 접점 채터링으로 간주하고 무시
    if (now_ms - g_motor_sw1_last_ms >= MOTOR_SW_DEBOUNCE_MS)
    {
        g_motor_sw1_last_ms = now_ms;
        g_motor_req_dir = MOTOR_DIR_CW;
    }
}

// 스위치 2(D3 = INT1) 하강 엣지 ISR: 모터 역회전(CCW) 3초 요청 등록
void motor_sw2_isr()
{
    unsigned long now_ms = millis();

    // 50ms 이내 반복 트리거는 접점 채터링으로 간주하고 무시
    if (now_ms - g_motor_sw2_last_ms >= MOTOR_SW_DEBOUNCE_MS)
    {
        g_motor_sw2_last_ms = now_ms;
        g_motor_req_dir = MOTOR_DIR_CCW;
    }
}

// 모든 스위치 인터럽트(PCINT20, PCINT2, INT0, INT1)를 일괄 활성화하는 초기화 함수
// 주의: setup()에서 sound_init(), LR_motor_init(), serial_init() 완료 후 마지막에 호출
void interrupt_init()
{
    noInterrupts();

    // 1. 스위치 3(D4 = PD4 = PCINT20) 핀 변화 인터럽트 활성화
    PCMSK2 |= (1 << PCINT20);               // D4(PCINT20) 핀만 마스크 허용 (D0~D3, D5~D7 간섭 없음)
    PCIFR = (1 << PCIF2);                   // 기존에 쌓여 있던 PCINT2 플래그 제거
    PCICR |= (1 << PCIE2);                  // Port D 그룹 핀 변화 인터럽트 활성화

    // 2. 스위치 4(D10 = PB2 = PCINT2) 핀 변화 인터럽트 활성화
    g_sw4_prev_state = (uint8_t)(PINB & (1 << PINB2));
    g_sw4_toggle_req = false;
    g_sw4_last_ms = 0UL;
    PCMSK0 |= (1 << PCINT2);                // D10(PCINT2) 핀만 마스크 허용 (D8~D13 다른 핀 간섭 없음)
    PCIFR = (1 << PCIF0);                   // 기존에 쌓여 있던 PCINT0 플래그 제거
    PCICR |= (1 << PCIE0);                  // Port B 그룹 핀 변화 인터럽트 활성화

    // 3. 스위치 1(D2 = INT0), 스위치 2(D3 = INT1) 기존 인터럽트 플래그 제거
    EIFR = (1 << INTF0) | (1 << INTF1);

    interrupts();

    // 4. 외부 인터럽트 INT0/INT1 하강 엣지(눌림) 콜백 등록
    attachInterrupt(digitalPinToInterrupt(PIN_SW1), motor_sw1_isr, FALLING);
    attachInterrupt(digitalPinToInterrupt(PIN_SW2), motor_sw2_isr, FALLING);
}