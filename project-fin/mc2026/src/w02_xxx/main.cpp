#include <Arduino.h>

const int First_LED_PIN = 2; // 첫 번째 LED 핀 번호가 2임.
const int LED_COUNT = 8;     // LED 개수는 8개임.

const int First_SW_PIN = 10; // 첫 번째 스위치 핀 번호가 10임.
const int SW_cnt = 3;        // 스위치 개수는 4개임.

// 아래 두개는 ACTIVE LOW 회로에서 LED를 켜고 끄는 값을 정의한 것임.
const byte ALL_on = 0xFF;  // 모든 LED를 켜는 값 (11111111)
const byte ALL_off = 0x00; // 모든 LED를 끄는 값 (00000000)

void led_write(byte value) // 8bit value를 받아서 LED를 점등하는 함수
{
  value = ~value; // value를 반전시킴. (0은 1로, 1은 0으로)

  for (int i = 0; i < LED_COUNT; i++) // LED의 개수만큼 반복하여 하나씩 LED 점등
  {
    digitalWrite(First_LED_PIN + i,
                 (value >> i) &
                     0x01); // LED의 시작 핀 부터 하나씩 점등.
                            // 위 (value >> i) & 0x01 은 i번 비트를 추출하여 i번 핀에 전달.
  }
}

byte sw_read() // 스위치 상태를 읽어오는 함수
{
  byte value = 0;

  for (int i = 0; i < SW_cnt; i++) {
    if (digitalRead(First_SW_PIN + i) == LOW) // 스위치가 눌렸는지 확인
    {
      value = value | (1 << i); // 스위치가 눌렸으면 해당 비트를 1로 설정
    }
  }
  return value;
}

byte prev_sw = 0; // 직전 스위치 상태를 저장

byte sw_pressed() {
  byte now = sw_read();       // 현재 스위치 상태를 읽어옴
  byte edge = now & ~prev_sw; // 현재 상태와 직전 상태를 비교하여 눌린 스위치만 추출

  prev_sw = now; // 현재 상태를 직전 상태로 업데이트
  return edge;
}

// 과제
void LED_shift(int count, int delay_time) // led를 shift 점등 함수, count만큼 반복
{
  byte value = 0x01;

  for (int j = 0; j < count; j++) // count만큼 반복
  {
    for (int i = 0; i < LED_COUNT; i++) {
      if (j > 0 && i == 0) {
        continue; // 2번째 반복부터는 i가 0일 때 건너뜀 (LED 점등이 겹치지 않도록)
      }
      led_write(value << i); // LED 점등
      delay(delay_time);     // delay_time 만큼 대기
    }

    for (int i = LED_COUNT - 2; i >= 0; i--) {
      led_write(value << i); // LED 점등
      delay(delay_time);     // delay_time 만큼 대기
    }
  }
}

void LED_alternate(int count, int delay_time) // led를 alternate 점등 함수, count만큼 반복
{
  for (int j = 0; j < count; j++) // count만큼 반복
  {
    led_write(0xAA); // 10101010 점등
    delay(delay_time);
    led_write(0x55); // 01010101 점등
    delay(delay_time);
  }
}

void LED_cross(int count, int delay_time) // led를 cross 점등 함수, count만큼 반복
{
  for (int j = 0; j < count; j++) // count만큼 반복
  {
    for (int i = 0; i < LED_COUNT; i++) {
      if (j > 0 && i == 0) {
        continue; // 2번째 반복부터는 i가 0일 때 건너뜀 (LED 점등이 겹치지 않도록)
      }
      led_write(1 << i | 1 << (LED_COUNT - 1 - i)); // LED 점등
      delay(delay_time);                            // delay_time 만큼 대기
    }
  }
}

void setup() {
  for (int i = 0; i < LED_COUNT; i++) // LED의 개수만큼 반복하여 하나씩 핀 모드 설정
  {
    pinMode(First_LED_PIN + i, OUTPUT); // LED의 시작 핀 부터 하나씩 OUTPUT으로 설정.
  }

  for (int i = 0; i < SW_cnt; i++) // 스위치의 개수만큼 반복하여 하나씩 핀 모드 설정
  {
    pinMode(First_SW_PIN + i, INPUT_PULLUP); // 스위치의 시작 핀 부터 하나씩 INPUT_PULLUP으로 설정.
  }

  led_write(ALL_on); // LED 모두 끄기
}

void loop() {
  byte now_pressed = sw_pressed(); // 현재 눌린 스위치 상태를 읽어옴
  if (now_pressed & 0x01) {
    LED_shift(2, 100); // 스위치 1번이 눌렸을 때 LED shift 점등 함수 호출
  } else if (now_pressed & (0x01 << 1)) {
    LED_alternate(2, 500); // 스위치 2번이 눌렸을 때 LED alternate 점등 함수 호출
  } else if (now_pressed & (0x01 << 2)) {
    LED_cross(2, 100); // 스위치 3번이 눌렸을 때 LED cross 점등 함수 호출
  }
  led_write(ALL_on); // LED 모두 끄기
}

// int pos = 0; // 켜질 LED의 위치
// byte position = 0;

// void loop() {
//   led_write(position);             // pos 위치의 LED를 켬
//   byte now_pressed = sw_pressed(); // 현재 눌린 스위치 상태를 읽어옴
//   if (now_pressed & 0x01)          // 스위치 1번이 눌렸는지 확인
//   {
//     if (position != 0) // position이 0일때(즉, 최초 실행 시) pos를 증가시키지 않음
//     {
//       if (pos <= LED_COUNT - 1) // pos가 LED 개수보다 작거나 같으면
//       {
//         pos++; // pos를 증가시킴
//       }
//       if (pos > LED_COUNT - 1) {
//         pos = 0; // pos가 LED 개수보다 크면 0으로 초기화
//       }
//     }
//     position = 1 << pos;         // pos 위치의 LED를 켜기 위한 비트마스크 생성
//   } else if (now_pressed & 0x02) // 스위치 2번이 눌렸는지 확인
//   {
//     led_write(1 << pos); // pos 위치의 LED를 켬

//     if (pos >= 0) {
//       pos--; // pos를 감소시킴
//     }
//     if (pos < 0) {
//       pos = 7; // pos가 0보다 작으면 7으로 초기화
//     }
//     position = 1 << pos; // pos 위치의 LED를 켜기 위한 비트마스크 생성
//   }

//   delay(10); // 10ms 대기
// }
