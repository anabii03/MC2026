/*
 * main.cpp - Arduino UNO R3 기말과제 멀티파일 통합 진입점
 */

#include "../header/link.h"

// 전원 인가 또는 리셋 시 1회 실행되는 통합 초기화 함수
void setup()
{
    // 1. 센서·출력·모터 하드웨어 및 스위치 핀(INPUT_PULLUP) 우선 초기화
    distance_init();
    brightness_init();
    sound_init();
    LR_motor_init();

    // 2. 시리얼 통신(9600 bps) 시작 및 부팅 패킷(BOOT) -> STATUS -> 초기 입력 모드 출력
    serial_init();

    // 3. 모든 핀 모드·타이머·부팅 출력 완료 후 스위치 1~4 인터럽트 일괄 활성화
    interrupt_init();
}

// 전원이 켜져 있는 동안 계속 반복 실행되는 논블로킹 메인 루프
void loop()
{
    serial_update();
    LR_motor_update();
    sound_update();
    brightness_update();
    distance_update();
}