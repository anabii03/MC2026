#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include "linkinter.h"

const int NEO_PIN = A4;   // NeoPixel data pin(PB6)
const int LED_COUNT = 16; // Counts of LED in RING

const int SW_PIN = 10; // 스위치 핀 번호가 10(PB2)-PCINT2임.

Adafruit_NeoPixel ring(LED_COUNT, NEO_PIN, NEO_GRBW + NEO_KHZ800);

uint32_t redColor;
uint32_t blueColor;
uint32_t greenColor;
uint32_t whiteColor;

uint32_t STAR_Color;

const int Star_point[] = {0, 6, 13, 3, 10};

// 0번 LED를 color로 on
void led_on(uint32_t color, int idx) {
  for (int i = 0; i < LED_COUNT; i++) {
    if (i == idx) {
      ring.setPixelColor(i, color); // 0번 LED를 color로 켜기
    } else {
      ring.setPixelColor(i, 0); // 나머지 LED는 끄기
    }
  }
  ring.show(); // show()를 호출해야 실제로 LED에 반영됨
}

void led_ring_shift(uint32_t color) {
  for (int i = 0; i < LED_COUNT; i++) {
    for (int j = 0; j < LED_COUNT; j++) {
      if (j == i) {
        ring.setPixelColor(j, color); // 0번 LED를 color로 켜기
      } else {
        ring.setPixelColor(j, 0); // 나머지 LED는 끄기
      }
    }
    ring.show(); // show()를 호출해야 실제로 LED에 반영됨
    delay(100);  // 0.1초 대기
  }
}

// LED를 모두 끄기
void led_all_off() {
  ring.clear(); // 16개 색 모두 0
  ring.show();  // show()를 호출해야 실제로 LED에 반영됨
}

// led 전부 키기
void led_all_on(uint32_t color) {
  for (int i = 0; i < LED_COUNT; i++) {
    ring.setPixelColor(i, color); // 모든 LED를 color로 켜기
  }
  ring.show(); // show()를 호출해야 실제로 LED에 반영됨
}

// LED 밝기 변화
void led_ring_brightness() {
  for (int i = 0; i < 45; i++) {
    led_all_on(ring.Color(0, i * 5, 0, 0)); // 모든 LED를 color로 켜기
    delay(100);
  }

  for (int i = 45; i >= 0; i--) {
    led_all_on(ring.Color(0, 0, 0, i * 2)); // 모든 LED를 color로 켜기
    delay(100);
  }
}

int i = 0;
int j = 0;

void led_star(uint32_t color) {
  ring.setPixelColor(Star_point[i], color);
  ring.show(); // show()를 호출해야 실제로 LED에 반영됨
}

void star_cycle(uint32_t color) {
  for (int k = 0; k < LED_COUNT; k++) {
    if (k == (Star_point[0] + j) % LED_COUNT || k == (Star_point[1] + j) % LED_COUNT ||
        k == (Star_point[2] + j) % LED_COUNT || k == (Star_point[3] + j) % LED_COUNT ||
        k == (Star_point[4] + j) % LED_COUNT)
      ring.setPixelColor(k, color);
    else {
      ring.setPixelColor(k, 0);
    }
  }
  ring.show(); // show()를 호출해야 실제로 LED에 반영됨
}

void task() {
  if (i == 0) {
    led_all_off();
  }
  if (i < 5) {
    led_star(STAR_Color);
    i++;
  } else {
    star_cycle(STAR_Color);
    j++;

    if (j == LED_COUNT) {
      j = 0;
      i = 0;
    }
  }
}

void setup() {
  ring.begin();  // NeoPixel 초기화
  led_all_off(); // LED 모두 끄기

  redColor = ring.Color(5, 0, 0, 0);   // R/G/B/W 순서로 색 지정, 0~255
  blueColor = ring.Color(0, 0, 5, 0);  // R/G/B/W 순서로 색 지정, 0~255
  greenColor = ring.Color(0, 5, 0, 0); // R/G/B/W 순서로 색 지정, 0~255
  whiteColor = ring.Color(0, 0, 0, 5); // R/G/B/W 순서로 색 지정, 0~255

  STAR_Color = ring.Color(5, 5, 0, 0); // R/G/B/W 순서로 색 지정, 0~255
  pinMode(SW_PIN, INPUT_PULLUP);
  interrupt_setup();
}

void loop() {
  interrupt_loop();
}
