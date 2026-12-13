#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

const int CDS_PIN = A3;     // PC3 -ADC3
const long R_FIXED = 10000; // 고정 저항 10k옴

const int First_LED_PIN = 2; // 첫 번째 LED 핀 번호가 2임.
const int LED_COUNT = 8;     // LED 개수는 8개임.
const int THRESHOLD = 300;   // 빛의 세기가 300보다 작을 경우가 어둡다.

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

// void tx_char(char txChar) {
//   Serial.write(txChar);
// }

// void tx_str(char* txStr, int len) {
//   for (int i = 0; i < len; i++) {
//     tx_char(txStr[i]);
//   }
// }

// void Myprintf(const char* fmt, ...) {
//   char text[96];
//   va_list args;

//   va_start(args, fmt);
//   vsnprintf(text, sizeof(text), fmt, args);
//   va_end(args);

//   tx_str(text, strlen(text));
// }

int led_count = 0;

void setup() {
  for (int i = 0; i < LED_COUNT; i++) // LED의 개수만큼 반복하여 하나씩 핀 모드 설정
  {
    pinMode(First_LED_PIN + i, OUTPUT); // LED의 시작 핀 부터 하나씩 OUTPUT으로 설정.
  }

  Serial.begin(9600);
}

int prev = 1;

void loop() {
  int adc = analogRead(CDS_PIN); // 0 ~ 1023

  if (adc <= THRESHOLD && prev > THRESHOLD) {
    // 빛의 세기가 밝아 졌다가 어두워진 경우에만 LED 카운트를 1 증가
    led_count++;
    if (led_count > 255)
      led_count = 0; // led 카운트가 255를 초과하게 되면 0으로 초기화
  }

  prev = adc;
  led_write(byte(led_count));

  delay(300);
}
