#include <Arduino.h>

const int First_LED_PIN = 2; // 첫 번째 LED 핀 번호가 2임.
const int LED_COUNT = 8;     // LED 개수는 8개임.

// 아래 두개는 ACTIVE LOW 회로에서 LED를 켜고 끄는 값을 정의한 것임.
const byte ALL_on = 0xFF;  // 모든 LED를 켜는 값 (11111111)
const byte ALL_off = 0x00; // 모든 LED를 끄는 값 (00000000)

const int period = 500; // LED의 깜빡임 주기는 0.5초로 고정하기 위한 상수.
// LED 전체 점등
/* 8bit 값을 LED에 한꺼번에 전달
   가장 오른쪽이 D2, 가장 왼쪽이 D9 (비트)

   회로는 ACTIVE LOW(LOW일때 LED 점등)
   함수 내부에서만 value를 반전시켜서 LED를 점등하도록 함.
   즉 다른 상황에서는 1일 때 ON이 될 수 있다.
*/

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

void LED_shift(int count, int delay_time) // led를 shift 점등 함수, count만큼 반복
{
  byte value = 0x01;

  for (int j = 0; j < count; j++) // count만큼 반복
  {
    for (int i = 0; i < LED_COUNT; i++) {
      led_write(value << i); // LED 점등
      delay(delay_time);     // delay_time 만큼 대기
    }

    for (int i = LED_COUNT - 2; i >= 0; i--) {
      led_write(value << i); // LED 점등
      delay(delay_time);     // delay_time 만큼 대기
    }
    led_write(ALL_off); // LED 모두 끄기
    delay(delay_time);  // delay_time 만큼 대기
  }
}

void setup() {
  for (int i = 0; i < LED_COUNT; i++) // LED의 개수만큼 반복하여 하나씩 핀 모드 설정
  {
    pinMode(First_LED_PIN + i, OUTPUT); // LED의 시작 핀 부터 하나씩 OUTPUT으로 설정.
  }
}

void loop() {

  led_write(ALL_on); // LED를 shift 점등하는 함수 호출

  delay(500);

  led_write(ALL_off);

  delay(500);
}
