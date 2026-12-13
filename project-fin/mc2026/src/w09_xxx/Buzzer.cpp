#include <Arduino.h>
#include <avr/interrupt.h>
#include "buzzer.h"

const int BUZZER_PIN = A2; // 부저 핀 번호

#define OCR_OF(f) (unsigned int)(F_CPU / (16UL * f) - 1) // f Hz를 만들기 위한 OCR 값 계산

ISR(TIMER1_COMPA_vect) {
  PORTC = PORTC ^ (1 << PORTC2); // PORTC2 핀 상태 반전
}

void timer1_init() {
  pinMode(BUZZER_PIN, OUTPUT); // 부저 핀을 출력으로 설정

  TCCR1A = 0x00;                       // Timer/Counter1 Control Register A 초기화
  TCCR1B = (1 << WGM12) | (1 << CS11); // CTC 모드, 분주비 8 설정
}

void play(unsigned int ocr) {
  noInterrupts();                  // 인터럽트 비활성화
  OCR1A = ocr;                     // OCR1A 레지스터에 OCR 값 설정
  TCNT1 = 0;                       // Timer/Counter1 초기화
  TIMSK1 = TIMSK1 | (1 << OCIE1A); // 비교 일치 인터럽트 활성화
  interrupts();                    // 인터럽트 활성화
}

void stop() {
  TIMSK1 = TIMSK1 & ~(1 << OCIE1A); // 비교 일치 인터럽트 비활성화
  PORTC = PORTC & ~(1 << PORTC2);   // PORTC2 핀 LOW로 설정
}

const unsigned int OCR_LA = OCR_OF(880); // A4 음의 OCR 값

void buzzer_setup() {
  pinMode(BUZZER_PIN, OUTPUT); // 부저 핀을 출력으로 설정

  timer1_init(); // Timer1 초기화
}

void buzzer_LOOP(float delayTime) {
  if (delayTime > 30) {
    // 1. 30cm 초과: 타이머 인터럽트 끄고 핀 LOW로 설정
    stop();
  } else if (delayTime > 10 && delayTime <= 30) {
    // 2. 10cm 초과 ~ 30cm 이하: 50ms 동안 울리고, 거리 비례 시간만큼 끄고 대기
    play(OCR_LA);                  // 440Hz 인터럽트 시작
    delay((int)(delayTime * 10));  // 거리에 비례하여 소리 울림.
    TIMSK1 &= ~(1 << OCIE1A);      // 인터럽트 끄기 (소리 멈춤)
    digitalWrite(BUZZER_PIN, LOW); // 부저 핀 LOW 초기화
  } else {
    // 3. 10cm 이하: 연속음 (인터럽트를 끄지 않고 계속 유지!)
    // 이미 인터럽트가 켜져 있다면 TCNT1을 0으로 리셋하지 않도록 조건 확인
    if (!(TIMSK1 & (1 << OCIE1A))) {
      play(OCR_LA);
    }
  }
}
