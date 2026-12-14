/*
 * sound.cpp - 스위치3 누름 유지 기반 부저(라, 440Hz) 음량 제어 및 서보모터 각도 표시
 *
 * link.h 핀 연계
 *   - PIN_POT    : A0 (가변저항 입력, 0 ~ 1023)
 *   - PIN_BUZZER : A2 (수동 부저 출력, PC2 -> Timer2 CTC 인터럽트로 440Hz 듀티비 제어)
 *   - PIN_SERVO  : D9 (SG90 서보모터, PB1/OC1A -> Timer1 하드웨어 Fast PWM 제어)
 *   - PIN_SW3    : D4 (우측 스위치, INPUT_PULLUP -> 누르고 있는 동안 LOW일 때만 소리 출력)
 *
 * 타이머 배분 및 계산
 *   1) Timer1 (서보모터 D9, Fast PWM 모드 14, 분주 8)
 *      - 1틱 = 8 / 16MHz = 0.5us
 *      - 주기 20ms = 40,000틱 -> ICR1 = 39999
 *      - 0도(500us) = 1000틱, 180도(2400us) = 4800틱
 *   2) Timer2 (부저 A2, CTC 모드 2, 분주 256)
 *      - 1틱 = 256 / 16MHz = 16us
 *      - 라(440Hz) 1주기 = 16MHz / (256 * 440) = 약 142틱 -> OCR2A = 141 (실제 440.14Hz)
 *      - OCR2B를 0(무음) ~ 71(듀티 50%, 최대 음량) 범위로 조절하여 소리 크기 변경
 */

#include "../header/link.h"

// 서보모터 제어용 상수 (SG90 기준)
const unsigned int SERVO_TOP = 39999U;         // 20ms(50Hz) 주기용 ICR1 값
const unsigned int SERVO_PULSE_MIN = 500U;     // 0도 펄스 폭 (us)
const unsigned int SERVO_PULSE_MAX = 2400U;    // 180도 펄스 폭 (us)

// 부저 제어용 상수 (라 = 440Hz, Timer2 분주 256)
const uint8_t BUZZER_OCR_TOP = 141U;           // 0 ~ 141 (142틱) = 440.14Hz
const uint8_t BUZZER_MAX_DUTY = 71U;           // 50% 듀티비 (수동 부저 최대 음량)

// 갱신 및 스위치 디바운싱 주기 상수
const unsigned long SOUND_INTERVAL_MS = 20UL;  // 가변저항·서보 갱신 간격 (20ms)
const unsigned long SW3_DEBOUNCE_MS = 20UL;    // 스위치3 채터링 제거 시간 (20ms)

// ISR과 메인 코드가 공유하는 부저 듀티 틱 값 (컴파일러 최적화 방지용 volatile)
volatile uint8_t g_buzzer_duty_ticks = 0;

// 부저·서보 상태 추적 변수
unsigned long g_last_sound_ms = 0;
int g_servo_angle = -1;                        // 마지막으로 서보에 보낸 각도
uint8_t g_prev_duty = 0;                       // 마지막으로 부저에 실제 적용된 듀티 틱
uint8_t g_current_duty = 0;                    // 현재 가변저항 값에 대응하는 목표 듀티 틱
bool g_sound_enabled = false;                  // 스위치3이 눌려 있는지 여부 (true일 때만 출력)

// 스위치3(PIN_SW3: D4) 채터링 제거용 상태 변수
int g_sw3_last = HIGH;                         // 직전에 읽은 원시 스위치 값
int g_sw3_stable = HIGH;                       // 채터링을 걸러낸 확정 스위치 값
unsigned long g_sw3_changed_ms = 0;            // 스위치 값이 마지막으로 바뀐 시각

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

// 부저 듀티 틱(0 ~ 71)을 반영해 440Hz 소리 크기 제어
void buzzer_set_duty(uint8_t duty)
{
    if (duty == g_prev_duty)
    {
        return;
    }

    if (duty == 0)
    {
        // 듀티가 0이면 인터럽트를 끄고 핀을 LOW로 내려 완전 무음 처리
        noInterrupts();
        g_buzzer_duty_ticks = 0;
        TIMSK2 &= ~((1 << OCIE2A) | (1 << OCIE2B));
        PORTC &= ~(1 << PORTC2);
        interrupts();
    }
    else if (g_prev_duty == 0)
    {
        // 무음 상태에서 처음 소리를 켤 때 카운터와 플래그를 정리하고 인터럽트 활성화
        noInterrupts();
        g_buzzer_duty_ticks = duty;
        OCR2B = duty;
        TCNT2 = 0;
        TIFR2 = (1 << OCF2A) | (1 << OCF2B);
        TIMSK2 |= (1 << OCIE2A) | (1 << OCIE2B);
        interrupts();
    }
    else
    {
        // 이미 소리가 나는 중에는 목표 듀티만 갱신 (다음 주기 시작 시 부드럽게 반영)
        noInterrupts();
        g_buzzer_duty_ticks = duty;
        interrupts();
    }

    g_prev_duty = duty;
}

// 스위치3(PIN_SW3: D4) 채터링을 제거하고 누르고 있는 상태(LOW)일 때만 부저 활성화
void update_sw3(unsigned long now_ms)
{
    int sw = digitalRead(PIN_SW3);

    // 값이 바뀔 때마다 변화 시각을 다시 기록
    if (sw != g_sw3_last)
    {
        g_sw3_last = sw;
        g_sw3_changed_ms = now_ms;
    }

    // 20ms 이상 같은 상태가 유지되면 실제 입력으로 확정
    if (sw != g_sw3_stable && (now_ms - g_sw3_changed_ms >= SW3_DEBOUNCE_MS))
    {
        g_sw3_stable = sw;

        // INPUT_PULLUP이므로 눌려 있는 동안(LOW)에만 true, 떼면(HIGH) 즉시 false
        g_sound_enabled = (g_sw3_stable == LOW);

        if (g_sound_enabled)
        {
            buzzer_set_duty(g_current_duty);
        }
        else
        {
            buzzer_set_duty(0);
        }
    }
}

// setup()에서 한 번 호출하는 초기화 함수 (link.h에 선언됨)
void sound_init()
{
    // 우측 스위치(D4) 내부 풀업 초기화
    pinMode(PIN_SW3, INPUT_PULLUP);
    g_sw3_last = digitalRead(PIN_SW3);
    g_sw3_stable = g_sw3_last;

    // 전원 인가 직후 현재 가변저항 위치에 맞춰 서보 초기 각도와 목표 듀티 계산
    int adc = read_pot_avg();
    g_servo_angle = pot_to_angle(adc);
    g_current_duty = (uint8_t)(((long)adc * BUZZER_MAX_DUTY) / 1023L);

    servo_hw_init(g_servo_angle);
    buzzer_hw_init();

    // 초기화 시점의 스위치3 상태 반영 (평소 HIGH이므로 무음 시작)
    g_sound_enabled = (g_sw3_stable == LOW);
    if (g_sound_enabled)
    {
        buzzer_set_duty(g_current_duty);
    }
    else
    {
        buzzer_set_duty(0);
    }
}

// loop()에서 계속 호출하는 갱신 함수 (link.h에 선언됨)
void sound_update()
{
    unsigned long now_ms = millis();

    // 1. 스위치3 누름·뗌 상태는 지연 없이 매 loop마다 확인하여 반응성 확보
    update_sw3(now_ms);

    // 2. 가변저항·서보 갱신 주기(20ms) 확인
    if (now_ms - g_last_sound_ms < SOUND_INTERVAL_MS)
    {
        return;
    }
    g_last_sound_ms = now_ms;

    // 3. 가변저항 평균값 읽기 (0 ~ 1023)
    int adc = read_pot_avg();

    // 4. 서보모터 각도 갱신 (2도 이상 변하거나 양 끝 0/180도일 때만 이동해 떨림 방지)
    int angle = pot_to_angle(adc);
    if (abs(angle - g_servo_angle) >= 2 || angle == 0 || angle == 180)
    {
        g_servo_angle = angle;
        servo_write_angle(g_servo_angle);
    }

    // 5. 목표 음량(듀티 0 ~ 71) 계산 후, 스위치3을 누르고 있을 때만 부저 출력
    g_current_duty = (uint8_t)(((long)adc * BUZZER_MAX_DUTY) / 1023L);
    if (g_sound_enabled)
    {
        buzzer_set_duty(g_current_duty);
    }
    else
    {
        buzzer_set_duty(0);
    }
}