/*각 소스 파일들을 이어주기 위한 link.h 헤더파일*/
#include <Arduino.h>
#include <avr/interrupt.h>
#include <string.h>
#include <stdarg.h>
#include <stdio.h>
#include <Adafruit_NeoPixel.h>
#include <DHT.h>

// 아날로그 핀 매핑 (A0 ~ A5)
const int PIN_POT = A0;    // 가변저항 입력
const int PIN_CDS = A1;    // 조도센서 입력
const int PIN_BUZZER = A2; // 수동 부저 출력
const int PIN_LED = A3;    // 단색 LED 출력 (Active Low)
const int PIN_RELAY = A4;      // 릴레이 모듈 제어 출력
const int PIN_DHT = A5;        // DHT22 온습도센서 데이터 핀

// 스위치 핀 매핑 (내부 풀업 INPUT_PULLUP 사용)
const int PIN_SW1 = 2;
const int PIN_SW2 = 3;
const int PIN_SW3 = 4;
const int PIN_SW4 = 10;

// TB6612FNG DC 모터 드라이버 핀 매핑
const int PIN_MOTOR_PWMA = 5;  // 속도 제어용 PWM (Timer0 기반)
const int PIN_MOTOR_AIN1 = 7;  // 방향 제어 1
const int PIN_MOTOR_AIN2 = 6;  // 방향 제어 2
const int PIN_MOTOR_STBY = 13; // 드라이버 활성화(Enable)

// 기타 센서 및 액추에이터 핀 매핑
const int PIN_NEOPIXEL = 8;    // NeoPixel 16 LED 링 데이터 입력
const int PIN_SERVO = 9;       // SG90 서보모터 제어 신호 (Timer1 기반)
const int PIN_TRIG = 11;       // HC-SR04 초음파 송신(Trig)
const int PIN_ECHO = 12;       // HC-SR04 초음파 수신(Echo)

void distance_init();          // 온습도·초음파·NeoPixel 초기화
void distance_update();        // 주기적 측정 및 NeoPixel 갱신 (논블로킹)
