// 아두이노 기본 라이브러리 및 AVR 인터럽트/표준 라이브러리
#include <Arduino.h>
#include <avr/interrupt.h>
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

// 외부 라이브러리 (platformio.ini의 [env:wfinal_xxx] lib_deps에 등록된 항목)
#include <Adafruit_NeoPixel.h>
#include <DHT.h>

// =============================================================
// 아날로그 핀 매핑 (A0 ~ A5)
// =============================================================
const int PIN_POT = A0;        // 가변저항 입력 (AVR)
const int PIN_CDS = A1;        // 조도센서 입력 (CDS)
const int PIN_BUZZER = A2;     // 수동 부저 출력 (PC2, Timer2 제어)
const int PIN_LED = A3;        // 단색 LED 출력 (Active Low)
const int PIN_DHT = A4;        // DHT22 온습도센서 데이터 핀 (S)
const int PIN_RELAY = A5;      // 릴레이 모듈 제어 출력 (IN)

// =============================================================
// 스위치 핀 매핑 (내부 풀업 INPUT_PULLUP 사용)
// =============================================================
const int PIN_SW1 = 2;         // 하단 우측 스위치 1
const int PIN_SW2 = 3;         // 하단 우측 스위치 2
const int PIN_SW3 = 4;         // 우측 스위치 (누르는 동안 sound.cpp 부저 소리 출력)
const int PIN_SW4 = 10;        // 좌측 스위치

// =============================================================
// TB6612FNG DC 모터 드라이버 핀 매핑
// =============================================================
const int PIN_MOTOR_PWMA = 5;  // 속도 제어용 PWM (Timer0 기반)
const int PIN_MOTOR_AIN1 = 7;  // 방향 제어 1
const int PIN_MOTOR_AIN2 = 8;  // 방향 제어 2
const int PIN_MOTOR_STBY = 13; // 드라이버 활성화 (Enable)

// =============================================================
// 기타 센서 및 액추에이터 핀 매핑
// =============================================================
const int PIN_NEOPIXEL = 6;    // NeoPixel 16 LED 링 데이터 입력 (IN)
const int PIN_SERVO = 9;       // SG90 서보모터 제어 신호 (PB1 / OC1A, Timer1 기반)
const int PIN_ECHO = 11;       // HC-SR04 초음파 수신 (Echo)
const int PIN_TRIG = 12;       // HC-SR04 초음파 송신 (TRIG)

// =============================================================
// 모듈별 연계 함수 선언
// =============================================================

// distance.cpp (온습도 보정 초음파 거리 측정 + NeoPixel 16단계 역순 표시)
void distance_init();          // 온습도·초음파·NeoPixel 초기화
void distance_update();        // 주기적 측정 및 NeoPixel 갱신 (논블로킹)

// bringtness.cpp (조도센서 밝기 감지 + LED ON/OFF 제어)
void brightness_init();        // LED 핀 초기화 (초기 상태 소등)
void brightness_update();      // 조도센서 주기적 측정 및 LED 제어 (논블로킹)

// sound.cpp (스위치3 누름 유지 + 가변저항 기반 부저 440Hz 음량 제어 + 서보모터 각도 표시)
void sound_init();             // 스위치3·Timer1(서보)·Timer2(부저) 초기화
void sound_update();           // 스위치3 누름 상태 감지 및 가변저항 음량·각도 갱신 (논블로킹)

// LR_motor.cpp 모듈 함수 선언
void LR_motor_init();          // 릴레이·TB6612FNG·SW1/SW2(INT0/INT1 인터럽트) 초기화
void LR_motor_update();        // 스위치 요청 기반 3초 정·역회전 및 릴레이 안전 제어 (논블로킹)