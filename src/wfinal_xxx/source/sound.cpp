/*
 * sound.cpp - 가변저항(ADC) 또는 시리얼(Serial) 입력 기반 부저(라, 440Hz) 음량 및 서보 각도 제어
 * (Timer2 부저 ISR 및 스위치 3 PCINT20 인터럽트는 source/interrupt.cpp에서 처리)
 *
 * interrupt.h / link.h 핀 연계
 *   - PIN_POT    : A0 (가변저항 입력, 0 ~ 1023)
 *   - PIN_BUZZER : A2 (수동 부저 출력, PC2 -> Timer2 CTC 모드 440Hz 듀티비 제어)
 *   - PIN_SERVO  : D9 (SG90 서보모터, PB1/OC1A -> Timer1 하드웨어 Fast PWM 제어)
 *   - PIN_SW3    : D4 (우측 스위치, PD4/PCINT20, INPUT_PULLUP -> 인터럽트 즉시 반응)
 */

#include "../header/interrupt.h"

// 서보모터 제어용 상수 (SG90 기준)
const unsigned int SERVO_TOP = 39999U;         // 20ms(50Hz) 주기용 ICR1 값
const unsigned int SERVO_PULSE_MIN = 500U;     // 0도 펄스 폭 (us)
const unsigned int SERVO_PULSE_MAX = 2400U;    // 180도 펄스 폭 (us)

// 부저 제어용 상수 (라 = 440Hz, Timer2 분주 256)
const uint8_t BUZZER_OCR_TOP = 141U;           // 0 ~ 141 (142틱) = 440.14Hz
const uint8_t BUZZER_MAX_DUTY = 71U;           // 50% 듀티비 (수동 부저 최대 음량)

// 가변저항·서보 갱신 주기 상수
const unsigned long SOUND_INTERVAL_MS = 20UL;  // 갱신 간격 (20ms)

// ISR(PCINT2_vect)과 sound_update()에서 공용으로 갱신하는 직전 듀티 추적 변수
volatile uint8_t g_prev_duty = 0;

// 메인 루프 전용 상태 추적 변수
unsigned long g_last_sound_ms = 0UL;
int g_servo_angle = -1;                        // 마지막으로 서보에 보낸 각도
int g_volume_mode = VOLUME_MODE_ADC;           // 현재 볼륨 입력 모드 (기본값: 가변저항 ADC)
uint8_t g_volume_percent = 0;                  // 현재 볼륨 퍼센트 (0 ~ 100%)

// 부저 듀티 틱(0 ~ 71)을 Timer2에 즉시 반영하는 함수 (interrupt.h에 선언됨)
// 주의: 반드시 인터럽트가 차단된 상태(ISR 내부 또는 noInterrupts() 구간)에서만 호출
void buzzer_apply_duty_locked(uint8_t duty)
{
    if (duty == g_prev_duty)
    {
        return;
    }

    if (duty == 0)
    {
        // 듀티가 0이면 인터럽트를 끄고 핀을 LOW로 내려 완전 무음 처리
        g_buzzer_duty_ticks = 0;
        TIMSK2 &= ~((1 << OCIE2A) | (1 << OCIE2B));
        PORTC &= ~(1 << PORTC2);
    }
    else if (g_prev_duty == 0)
    {
        // 무음 상태에서 처음 소리를 켤 때 카운터와 플래그를 정리하고 인터럽트 활성화
        g_buzzer_duty_ticks = duty;
        OCR2B = duty;
        TCNT2 = 0;
        TIFR2 = (1 << OCF2A) | (1 << OCF2B);
        TIMSK2 |= (1 << OCIE2A) | (1 << OCIE2B);
    }
    else
    {
        // 이미 소리가 나는 중에는 목표 듀티만 갱신 (다음 주기 시작 시 부드럽게 반영)
        g_buzzer_duty_ticks = duty;
    }

    g_prev_duty = duty;
}

// 가변저항 값을 8번 읽어 평균을 내어 ADC 떨림(노이즈) 감소
int read_pot_avg()
{
    int sum = 0;
    for (int i = 0; i < 8; i++)
    {
        sum += analogRead(PIN_POT);
    }
    return (sum + 4) / 8; // +4는 정수 반올림 보정
}

// 가변저항 값(0 ~ 1023)을 서보 각도(0 ~ 180도, 약 5.68당 1도)로 변환
int pot_to_angle(int adc)
{
    // 1023 * 180 = 184140으로 16비트 int 범위를 넘으므로 long으로 계산
    return (int)(((long)adc * 180L) / 1023L);
}

// 각도(0 ~ 180도)를 Timer1 펄스 틱(1000 ~ 4800)으로 변환
unsigned int angle_to_ticks(int angle)
{
    unsigned int pulse_us = SERVO_PULSE_MIN
        + (unsigned int)(((long)angle * (long)(SERVO_PULSE_MAX - SERVO_PULSE_MIN)) / 180L);
    return pulse_us * 2U; // 1us = 2틱 (분주 8 기준)
}

// Timer1 하드웨어 Fast PWM(D9 = OC1A)으로 서보 각도 출력
void servo_write_angle(int angle)
{
    unsigned int ticks = angle_to_ticks(angle);

    // OCR1A는 16비트 레지스터이므로 쓰는 동안 인터럽트를 잠시 차단
    noInterrupts();
    OCR1A = ticks;
    interrupts();
}

// Timer1 초기 설정: D9(OC1A)에 20ms 주기 하드웨어 PWM 출력
void servo_hw_init(int initial_angle)
{
    pinMode(PIN_SERVO, OUTPUT);
    unsigned int init_ticks = angle_to_ticks(initial_angle);

    noInterrupts();
    // 아두이노 기본 PWM 설정을 덮어쓰고 Fast PWM 모드 14(TOP = ICR1)로 구성
    TCCR1A = (1 << COM1A1) | (1 << WGM11); // OC1A(D9) 비반전 출력, OC1B(D10 스위치) 미사용
    TCCR1B = (1 << WGM13) | (1 << WGM12);  // 클록 시작 전 모드만 먼저 설정
    ICR1 = SERVO_TOP;                      // 주기 20ms 설정
    OCR1A = init_ticks;                    // 초기 각도 설정
    TCNT1 = 0;
    TCCR1B |= (1 << CS11);                 // 분주 8로 타이머 시작
    interrupts();
}

// Timer2 초기 설정: 440Hz CTC 모드 준비 (초기에는 인터럽트 꺼둠 = 무음)
void buzzer_hw_init()
{
    digitalWrite(PIN_BUZZER, LOW);
    pinMode(PIN_BUZZER, OUTPUT);

    noInterrupts();
    TCCR2A = (1 << WGM21);                   // CTC 모드 (TOP = OCR2A), 핀 직접 출력 안 함
    TCCR2B = (1 << CS22) | (1 << CS21);      // Timer2 분주 256 (CS22=1, CS21=1, CS20=0)
    OCR2A = BUZZER_OCR_TOP;                  // 440Hz 주기 설정 (142틱)
    OCR2B = 0;
    TCNT2 = 0;
    TIFR2 = (1 << OCF2A) | (1 << OCF2B);     // 남아 있던 인터럽트 플래그 제거
    TIMSK2 = 0;                              // 초기에는 소리 끔
    interrupts();
}

// 목표 듀티 틱(0 ~ 71)을 인터럽트 보호 구간에서 현재 스위치 3 상태에 맞게 반영
void sound_update_duty_safe(uint8_t next_duty)
{
    noInterrupts();
    g_current_duty = next_duty;
    if (g_sound_enabled)
    {
        buzzer_apply_duty_locked(g_current_duty);
    }
    else
    {
        buzzer_apply_duty_locked(0);
    }
    interrupts();
}

// 가변저항 값(0 ~ 1023)을 볼륨 퍼센트·서보 각도·부저 듀티에 반영
void sound_apply_adc(int adc, bool force_servo)
{
    g_volume_percent = (uint8_t)(100 - ((long)adc * 100L) / 1023L);

    int angle = pot_to_angle(adc);
    if (force_servo || abs(angle - g_servo_angle) >= 2 || angle == 0 || angle == 180)
    {
        g_servo_angle = angle;
        servo_write_angle(g_servo_angle);
    }

    uint8_t next_duty = (uint8_t)(((long)adc * BUZZER_MAX_DUTY) / 1023L);
    sound_update_duty_safe(next_duty);
}

// 볼륨 입력 모드 전환 (serial.cpp에서 스위치 4 입력 시 호출)
void sound_set_input_mode(int mode)
{
    g_volume_mode = mode;

    // ADC 모드로 복귀하면 즉시 현재 가변저항 위치로 서보·음량 동기화
    if (g_volume_mode == VOLUME_MODE_ADC)
    {
        int adc = read_pot_avg();
        sound_apply_adc(adc, true);
    }
}

// 시리얼 모드에서 볼륨(0 ~ 100%)을 직접 설정하고 서보 각도·부저 음량에 즉시 반영
void sound_set_serial_volume(uint8_t vol)
{
    if (vol > 100)
    {
        vol = 100;
    }

    g_volume_percent = vol;

    // 서보 각도(0 ~ 180도)를 시리얼 볼륨 퍼센트에 비례해 즉시 이동
    int angle = (int)(((long)vol * 180L) / 100L);
    if (angle != g_servo_angle)
    {
        g_servo_angle = angle;
        servo_write_angle(g_servo_angle);
    }

    // 부저 듀티(0 ~ 71)를 시리얼 볼륨 퍼센트에 비례해 즉시 반영
    uint8_t next_duty = (uint8_t)(((long)vol * BUZZER_MAX_DUTY) / 100L);
    sound_update_duty_safe(next_duty);
}

// STATUS/개별 출력용 현재 볼륨(0 ~ 100%, 1바이트) 반환
uint8_t sound_get_volume()
{
    return g_volume_percent;
}

// setup()에서 한 번 호출하는 초기화 함수 (link.h에 선언됨)
void sound_init()
{
    // 우측 스위치(D4) 내부 풀업 초기화 (PCINT20 활성화는 interrupt_init()에서 수행)
    pinMode(PIN_SW3, INPUT_PULLUP);
    g_volume_mode = VOLUME_MODE_ADC;

    // 전원 인가 직후 현재 가변저항 위치에 맞춰 서보 초기 각도와 목표 볼륨·듀티 계산
    int adc = read_pot_avg();
    g_volume_percent = (uint8_t)(((long)adc * 100L) / 1023L);
    g_servo_angle = pot_to_angle(adc);
    uint8_t init_duty = (uint8_t)(((long)adc * BUZZER_MAX_DUTY) / 1023L);

    servo_hw_init(g_servo_angle);
    buzzer_hw_init();

    // 초기화 시점의 스위치 3 상태 반영 (평소 HIGH이므로 무음 시작)
    noInterrupts();
    g_prev_duty = 0;
    g_current_duty = init_duty;
    g_sw3_release_pending = false;
    g_sound_enabled = ((PIND & (1 << PIND4)) == 0);
    if (g_sound_enabled)
    {
        g_sw3_pressed_ms = millis();
        buzzer_apply_duty_locked(g_current_duty);
    }
    else
    {
        buzzer_apply_duty_locked(0);
    }
    interrupts();
}

// loop()에서 계속 호출하는 갱신 함수 (link.h에 선언됨)
void sound_update()
{
    unsigned long now_ms = millis();

    // 1. 누름 직후 보류된 스위치 3 뗌 신호가 있으면 20ms 경과 후 실제 핀 상태로 최종 확정
    noInterrupts();
    if (g_sw3_release_pending && (now_ms - g_sw3_pressed_ms >= SW3_DEBOUNCE_MS))
    {
        g_sw3_release_pending = false;

        if ((PIND & (1 << PIND4)) != 0)
        {
            g_sound_enabled = false;
            buzzer_apply_duty_locked(0);
        }
    }
    interrupts();

    // 2. 가변저항·서보 갱신 주기(20ms) 확인
    if (now_ms - g_last_sound_ms < SOUND_INTERVAL_MS)
    {
        return;
    }
    g_last_sound_ms = now_ms;

    // 3. 시리얼 제어 모드일 때는 가변저항(ADC) 값으로 덮어쓰지 않음
    if (g_volume_mode == VOLUME_MODE_SERIAL)
    {
        return;
    }

    // 4. 가변저항 평균값 읽기(0 ~ 1023) 및 서보·음량 반영
    int adc = read_pot_avg();

    sound_apply_adc(adc, false);
}