/*소스 파일들을 이어주기위한 헤더 파일*/

// 아두이노 기본 라이브러리 및 표준 라이브러리
#include <Arduino.h>
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

/*외부 라이브러리*/
#include <Adafruit_NeoPixel.h>
#include <DHT.h>

// 아날로그 핀 매핑 (A0 ~ A5)
const int PIN_POT = A0;        // 가변저항 입력 (AVR)
const int PIN_CDS = A1;        // 조도센서 입력 (CDS)
const int PIN_BUZZER = A2;     // 수동 부저 출력 (PC2)
const int PIN_LED = A3;        // 단색 LED 출력 (Active Low)
const int PIN_DHT = A4;        // DHT22 온습도센서 데이터 핀
const int PIN_RELAY = A5;      // 릴레이 모듈 제어 출력 (IN, H 트리거)

// 스위치 핀 매핑 (내부 풀업 INPUT_PULLUP 사용)
const int PIN_SW1 = 2;         // 하단 우측 스위치 1 (interrupt.cpp INT0 -> LR_motor 정회전)
const int PIN_SW2 = 3;         // 하단 우측 스위치 2 (interrupt.cpp INT1 -> LR_motor 역회전)
const int PIN_SW3 = 4;         // 우측 스위치 (interrupt.cpp PCINT20 -> sound 부저 출력)
const int PIN_SW4 = 10;        // 좌측 스위치

// TB6612FNG DC 모터 드라이버 핀 매핑
const int PIN_MOTOR_PWMA = 5;  // 속도 제어용 PWM (Timer0 기반)
const int PIN_MOTOR_AIN1 = 7;  // 방향 제어 1
const int PIN_MOTOR_AIN2 = 8;  // 방향 제어 2
const int PIN_MOTOR_STBY = 13; // 드라이버 활성화(Enable)

// 기타 센서 및 액추에이터 핀 매핑
const int PIN_NEOPIXEL = 6;    // NeoPixel 16 LED 링 데이터 입력
const int PIN_SERVO = 9;       // SG90 서보모터 제어 신호 (Timer1 OC1A)
const int PIN_ECHO = 11;       // HC-SR04 초음파 수신(Echo)
const int PIN_TRIG = 12;       // HC-SR04 초음파 송신(Trig)

// distance.cpp 모듈 함수 선언
void distance_init();          // 온습도·초음파·NeoPixel 초기화
void distance_update();        // 주기적 측정 및 NeoPixel 갱신 (논블로킹)

// bringtness.cpp 모듈 함수 선언
void brightness_init();        // 조도센서·단색 LED 초기화
void brightness_update();      // 주기적 조도 측정 및 LED 제어 (논블로킹)

// sound.cpp 모듈 함수 선언
void sound_init();             // 부저·서보·가변저항·우측 스위치 핀 초기화
void sound_update();           // 가변저항 연동 음량·서보 제어 및 스위치 채터링 보정 (논블로킹)

// LR_motor.cpp 모듈 함수 선언
void LR_motor_init();          // 릴레이·TB6612FNG·스위치 1/2 핀 초기화
void LR_motor_update();        // 스위치 요청 기반 3초 정·역회전 및 릴레이 안전 제어 (논블로킹)