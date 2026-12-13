#include <Arduino.h>
#include <avr/interrupt.h>
#include "linkinter.h"

const int SW_PIN_1 = 10; // 첫 번째 스위치 핀 번호가 10(PB2)-PCINT2임.

volatile byte sw_event = 0;            // 스위치 이벤트를 저장하는 변수
volatile unsigned long last_press = 0; // 마지막 스위치 눌림 시간을 저장하는 변수

volatile byte prev_pb = 0x04; // 이전 PortB 상태를 저장하는 변수, 초기값은 0x08(PB3이 HIGH)로 설정

int delayTime = 300; // 0.3초 대기(default)

ISR(PCINT0_vect) {
  byte now =
      PINB & 0x04; // 현재 PortB의 상태를 읽어옴. (PB2, PB3, PB4만 필요하므로 0x1C와 AND 연산)
  byte fell = prev_pb & ~now; // 눌린 스위치(1->0)만 추출
  prev_pb = now;              // 현재 상태를 prev_pb에 저장

  if (millis() - last_press < 200) {
    return; // 200ms 이내에 눌린 경우는 무시 (채터링 방지)
  }
  last_press = millis(); // 마지막 스위치 눌림 시간을 현재 시간으로 갱신

  if (fell & 0x04) // SW1이 눌린 경우
  {
    sw_event |= 0x01; // sw_event의 첫 번째 비트를 1로 설정
  }
}

unsigned long last_frame = 0; // 마지막 화면(지금 화면)을 띄운 시간

void interrupt_setup() {
  pinMode(SW_PIN_1, INPUT_PULLUP);

  // PCINT는 Arduino 함수가 없어 레지스터 직접 설정
  PCICR = PCICR | (1 << PCIE0);    // PORTB 그룹 사용
  PCMSK0 = PCMSK0 | (1 << PCINT2); // PB2 감시

  last_frame = millis();
}

void interrupt_loop() {
  byte event = sw_event; // sw_event를 읽어옴

  if (event != 0) {
    sw_event = 0; // sw_event를 초기화

    delayTime += 200;    // delayTime을 0.2초씩 증가
    if (delayTime > 500) // delayTime이 0.5초를 초과하면
    {
      delayTime = 100; // delayTime을 0.2초로 초기화
    }
  }

  if (millis() - last_frame >= (unsigned long)delayTime) // 화면 유지 시간 확인{
  {
    task();
    last_frame = millis();
  }
}
