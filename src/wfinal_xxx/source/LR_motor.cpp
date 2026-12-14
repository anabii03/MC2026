/*
 * LR_motor.cpp - 외부 인터럽트(INT0/INT1) 기반 릴레이 + TB6612FNG DC모터 3초 정·역회전 제어
 *
 * link.h 핀 연계
 *   - PIN_SW1        : D2 (하단 우측 스위치 1, INPUT_PULLUP, INT0 -> 정회전 3초)
 *   - PIN_SW2        : D3 (하단 우측 스위치 2, INPUT_PULLUP, INT1 -> 역회전 3초)
 *   - PIN_RELAY      : A5 (릴레이 IN, 트리거 점퍼 H -> HIGH 시 외부 5V를 TB6612FNG VM에 공급)
 *   - PIN_MOTOR_PWMA : D5 (TB6612FNG PWMA, Timer0 analogWrite 속도 제어)
 *   - PIN_MOTOR_AIN1 : D7 (TB6612FNG AIN1 방향 제어)
 *   - PIN_MOTOR_AIN2 : D8 (TB6612FNG AIN2 방향 제어)
 *   - PIN_MOTOR_STBY : D13 (TB6612FNG STBY 드라이버 활성화)
 *
 * 안전 동작 순서 (논블로킹 상태 머신)
 *   1) 시작 시: 모터 정지 유지 -> 릴레이 ON -> 20ms 안정화 대기 -> 모터 3초 구동
 *   2) 종료 시: 모터 먼저 정지(STBY LOW) -> 50ms 대기 -> 릴레이 OFF (접점 보호)
 *   3) 회전 중 반대 방향 입력 시: 모터 정지 -> 100ms 데드타임 -> 반대 방향 3초 구동
 */

#include "../header/link.h"

// 모터 속도 및 시간 관련 상수
const int MOTOR_PWM_SPEED = 255;                  // 모터 PWM 속도 (0 ~ 255, 필요 시 조절 가능)
const unsigned long MOTOR_RUN_MS = 3000UL;        // 스위치 1회 입력당 회전 유지 시간 (3초)
const unsigned long MOTOR_SW_DEBOUNCE_MS = 50UL;  // 스위치 채터링 무시 시간 (50ms)
const unsigned long MOTOR_RELAY_ON_WAIT_MS = 20UL;    // 릴레이 ON 후 접점 안정화 대기 시간 (20ms)
const unsigned long MOTOR_STOP_WAIT_MS = 50UL;        // 모터 정지 후 릴레이 OFF 전 대기 시간 (50ms)
const unsigned long MOTOR_DIR_CHANGE_WAIT_MS = 100UL; // 정·역회전 전환 시 관성 정지 대기 시간 (100ms)

// 모터 회전 방향 코드
const int MOTOR_DIR_NONE = 0;                     // 요청 없음 / 정지
const int MOTOR_DIR_CW = 1;                       // 정회전 (시계 방향)
const int MOTOR_DIR_CCW = 2;                      // 역회전 (반시계 방향)

// 모터 상태 머신 단계 코드
const int MOTOR_STATE_IDLE = 0;                   // 대기 상태 (모터 정지, 릴레이 OFF)
const int MOTOR_STATE_RELAY_ON_WAIT = 1;          // 릴레이 ON 후 안정화 대기 중
const int MOTOR_STATE_RUNNING = 2;                // 모터 3초 회전 중
const int MOTOR_STATE_DIR_CHANGE_WAIT = 3;        // 방향 전환 전 일시 정지 대기 중
const int MOTOR_STATE_RELAY_OFF_WAIT = 4;         // 모터 정지 후 릴레이 OFF 대기 중

// 인터럽트(ISR)와 메인 루프가 공유하는 변수 (컴파일러 최적화 방지용 volatile)
volatile int g_motor_req_dir = MOTOR_DIR_NONE;    // ISR에서 접수한 최신 회전 방향 요청
volatile unsigned long g_motor_sw1_last_ms = 0UL; // 스위치 1 마지막 유효 눌림 시각
volatile unsigned long g_motor_sw2_last_ms = 0UL; // 스위치 2 마지막 유효 눌림 시각

// 메인 루프 전용 상태 추적 변수
int g_motor_state = MOTOR_STATE_IDLE;             // 현재 상태 머신 단계
int g_motor_current_dir = MOTOR_DIR_NONE;         // 현재 회전 중인 방향
int g_motor_next_dir = MOTOR_DIR_NONE;            // 대기 완료 후 실행할 목표 방향
unsigned long g_motor_state_ms = 0UL;             // 현재 상태에 진입한 시각

// 스위치 1(D2 = INT0) 하강 엣지 ISR: 정회전(CW) 요청 등록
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

// 스위치 2(D3 = INT1) 하강 엣지 ISR: 역회전(CCW) 요청 등록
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

// 릴레이 전원 제어 (트리거 점퍼 H 기준: HIGH = VM 전원 공급, LOW = 차단)
void motor_relay_set(bool on)
{
    if (on)
    {
        digitalWrite(PIN_RELAY, HIGH);
    }
    else
    {
        digitalWrite(PIN_RELAY, LOW);
    }
}

// TB6612FNG 모터 정지 및 대기(Standby) 전환
void motor_driver_stop()
{
    analogWrite(PIN_MOTOR_PWMA, 0);
    digitalWrite(PIN_MOTOR_AIN1, LOW);
    digitalWrite(PIN_MOTOR_AIN2, LOW);
    digitalWrite(PIN_MOTOR_STBY, LOW);
}

// TB6612FNG 방향 설정 후 구동 시작 (실제 축이 반대면 AIN1/AIN2의 HIGH·LOW를 맞바꿈)
void motor_driver_run(int dir)
{
    if (dir == MOTOR_DIR_CW)
    {
        // 정회전 (시계 방향)
        digitalWrite(PIN_MOTOR_AIN1, HIGH);
        digitalWrite(PIN_MOTOR_AIN2, LOW);
    }
    else if (dir == MOTOR_DIR_CCW)
    {
        // 역회전 (반시계 방향)
        digitalWrite(PIN_MOTOR_AIN1, LOW);
        digitalWrite(PIN_MOTOR_AIN2, HIGH);
    }
    else
    {
        motor_driver_stop();
        return;
    }

    digitalWrite(PIN_MOTOR_STBY, HIGH);
    analogWrite(PIN_MOTOR_PWMA, MOTOR_PWM_SPEED);
}

// setup()에서 한 번 호출하는 초기화 함수 (link.h에 선언됨)
void LR_motor_init()
{
    // 부팅 직후 오동작 방지를 위해 출력 전환 전에 먼저 LOW 상태를 잡아둠
    digitalWrite(PIN_RELAY, LOW);
    pinMode(PIN_RELAY, OUTPUT);

    digitalWrite(PIN_MOTOR_PWMA, LOW);
    digitalWrite(PIN_MOTOR_AIN1, LOW);
    digitalWrite(PIN_MOTOR_AIN2, LOW);
    digitalWrite(PIN_MOTOR_STBY, LOW);
    pinMode(PIN_MOTOR_PWMA, OUTPUT);
    pinMode(PIN_MOTOR_AIN1, OUTPUT);
    pinMode(PIN_MOTOR_AIN2, OUTPUT);
    pinMode(PIN_MOTOR_STBY, OUTPUT);

    motor_driver_stop();
    motor_relay_set(false);

    // 스위치 1(D2), 스위치 2(D3) 내부 풀업 초기화
    pinMode(PIN_SW1, INPUT_PULLUP);
    pinMode(PIN_SW2, INPUT_PULLUP);

    // 상태 변수 초기화
    g_motor_req_dir = MOTOR_DIR_NONE;
    g_motor_sw1_last_ms = 0UL;
    g_motor_sw2_last_ms = 0UL;
    g_motor_state = MOTOR_STATE_IDLE;
    g_motor_current_dir = MOTOR_DIR_NONE;
    g_motor_next_dir = MOTOR_DIR_NONE;
    g_motor_state_ms = millis();

    // 초기화 중 쌓였을 수 있는 INT0/INT1 인터럽트 플래그를 비운 뒤 인터럽트 연결
    EIFR = (1 << INTF0) | (1 << INTF1);
    attachInterrupt(digitalPinToInterrupt(PIN_SW1), motor_sw1_isr, FALLING);
    attachInterrupt(digitalPinToInterrupt(PIN_SW2), motor_sw2_isr, FALLING);
}

// loop()에서 계속 호출하는 갱신 함수 (link.h에 선언됨)
void LR_motor_update()
{
    unsigned long now_ms = millis();

    // 1. 인터럽트에서 들어온 스위치 요청을 인터럽트 차단 구간에서 안전하게 꺼냄
    int req_dir = MOTOR_DIR_NONE;
    noInterrupts();
    req_dir = g_motor_req_dir;
    g_motor_req_dir = MOTOR_DIR_NONE;
    interrupts();

    // 2. 새로운 스위치 요청이 있으면 현재 상태에 맞게 전환 처리
    if (req_dir != MOTOR_DIR_NONE)
    {
        if (g_motor_state == MOTOR_STATE_IDLE)
        {
            // 대기 상태: 릴레이를 먼저 켜고 20ms 안정화 후 회전 시작
            g_motor_next_dir = req_dir;
            motor_driver_stop();
            motor_relay_set(true);
            g_motor_state = MOTOR_STATE_RELAY_ON_WAIT;
            g_motor_state_ms = now_ms;
        }
        else if (g_motor_state == MOTOR_STATE_RELAY_ON_WAIT)
        {
            // 릴레이 안정화 대기 중: 가장 최근 눌린 방향으로 목표 갱신
            g_motor_next_dir = req_dir;
        }
        else if (g_motor_state == MOTOR_STATE_RUNNING)
        {
            if (req_dir == g_motor_current_dir)
            {
                // 같은 방향 재입력: 릴레이 유지한 채 3초 타이머만 다시 시작
                g_motor_state_ms = now_ms;
            }
            else
            {
                // 반대 방향 입력: 모터 급반전 방지를 위해 먼저 정지 후 100ms 대기
                motor_driver_stop();
                g_motor_current_dir = MOTOR_DIR_NONE;
                g_motor_next_dir = req_dir;
                g_motor_state = MOTOR_STATE_DIR_CHANGE_WAIT;
                g_motor_state_ms = now_ms;
            }
        }
        else if (g_motor_state == MOTOR_STATE_DIR_CHANGE_WAIT)
        {
            // 방향 전환 대기 중: 최신 요청 방향으로 목표 갱신
            g_motor_next_dir = req_dir;
        }
        else if (g_motor_state == MOTOR_STATE_RELAY_OFF_WAIT)
        {
            // 릴레이를 끄기 직전에 새 요청이 들어오면 릴레이를 유지하고 방향 전환 대기로 이어감
            g_motor_next_dir = req_dir;
            g_motor_state = MOTOR_STATE_DIR_CHANGE_WAIT;
        }
    }

    // 3. 상태 머신 시간 경과 처리 (논블로킹)
    switch (g_motor_state)
    {
        case MOTOR_STATE_IDLE:
            break;

        case MOTOR_STATE_RELAY_ON_WAIT:
            if (now_ms - g_motor_state_ms >= MOTOR_RELAY_ON_WAIT_MS)
            {
                g_motor_current_dir = g_motor_next_dir;
                g_motor_next_dir = MOTOR_DIR_NONE;
                motor_driver_run(g_motor_current_dir);
                g_motor_state = MOTOR_STATE_RUNNING;
                g_motor_state_ms = now_ms;
            }
            break;

        case MOTOR_STATE_RUNNING:
            if (now_ms - g_motor_state_ms >= MOTOR_RUN_MS)
            {
                // 3초 완료: 모터를 먼저 정지시키고 50ms 뒤 릴레이 차단
                motor_driver_stop();
                g_motor_current_dir = MOTOR_DIR_NONE;
                g_motor_state = MOTOR_STATE_RELAY_OFF_WAIT;
                g_motor_state_ms = now_ms;
            }
            break;

        case MOTOR_STATE_DIR_CHANGE_WAIT:
            if (now_ms - g_motor_state_ms >= MOTOR_DIR_CHANGE_WAIT_MS)
            {
                g_motor_current_dir = g_motor_next_dir;
                g_motor_next_dir = MOTOR_DIR_NONE;
                motor_driver_run(g_motor_current_dir);
                g_motor_state = MOTOR_STATE_RUNNING;
                g_motor_state_ms = now_ms;
            }
            break;

        case MOTOR_STATE_RELAY_OFF_WAIT:
            if (now_ms - g_motor_state_ms >= MOTOR_STOP_WAIT_MS)
            {
                // 모터 완전 정지 후 릴레이 OFF하여 VM 외부 5V 차단
                motor_relay_set(false);
                g_motor_state = MOTOR_STATE_IDLE;
                g_motor_state_ms = now_ms;
            }
            break;

        default:
            motor_driver_stop();
            motor_relay_set(false);
            g_motor_current_dir = MOTOR_DIR_NONE;
            g_motor_next_dir = MOTOR_DIR_NONE;
            g_motor_state = MOTOR_STATE_IDLE;
            break;
    }
}