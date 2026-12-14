/*소스 파일들을 이어주기위한 헤더 파일*/

// 아두이노 기본 라이브러리 및 표준 라이브러리
#include <Arduino.h>
#include <string.h>
#include <stdarg.h>
#include <stdio.h>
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
const int PIN_SW4 = 10;        // 좌측 스위치 (interrupt.cpp PCINT2 -> 볼륨 입력 모드 전환)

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

// 볼륨 입력 모드 상수 (기본값: 가변저항 ADC, 스위치 4 입력 시 Serial 전환)
const int VOLUME_MODE_ADC = 0;                 // 가변저항(A0)으로 음량·서보 제어
const int VOLUME_MODE_SERIAL = 1;              // 시리얼(CMD_VOL)로 음량·서보 제어

// 시리얼 바이너리 프로토콜 상수 (| STX(1B) | CMD(1B) | LEN(1B, 최대 16) | DATA(0~16B) | ETX(1B) |)
const uint8_t PROTO_STX = (uint8_t)'<';
const uint8_t PROTO_ETX = (uint8_t)'>';
const uint8_t PROTO_DELIM = (uint8_t)'|';
const uint8_t PROTO_MAX_LEN = 16U;

// 시리얼 명령어 코드 (1바이트)
const uint8_t CMD_BOOT = 0x01U;                // 부팅 패킷 (LEN = 0, DATA 없음)
const uint8_t CMD_STATUS = 0x02U;              // 상태 조회/응답 (응답 LEN = 7)
const uint8_t CMD_VOL = (uint8_t)'9';                 // 시리얼 볼륨 설정 (LEN = 1, DATA = 0 ~ 100)
const uint8_t CMD_PRINT_VOL = (uint8_t)'1';    // 개별 볼륨 출력 (print_volume)
const uint8_t CMD_PRINT_TEMP = (uint8_t)'2';   // 개별 온도 출력 (print_temp)
const uint8_t CMD_PRINT_HUMI = (uint8_t)'3';   // 개별 습도 출력 (print_humi)
const uint8_t CMD_PRINT_DIST = (uint8_t)'4';   // 개별 거리 출력 (print_dist)
const uint8_t CMD_PRINT_BRINGT = (uint8_t)'5'; // 개별 조도 출력 (print_bringt)

// distance.cpp 모듈 함수 선언
void distance_init();
void distance_update();
float distance_get_temp();
float distance_get_humi();
float distance_get_dist();
bool distance_boot_check();

// bringtness.cpp 모듈 함수 선언
void brightness_init();
void brightness_update();
int brightness_get_cds();
bool brightness_boot_check();

// sound.cpp 모듈 함수 선언
void sound_init();
void sound_update();
void sound_set_input_mode(int mode);
void sound_set_serial_volume(uint8_t vol);
uint8_t sound_get_volume();

// LR_motor.cpp 모듈 함수 선언
void LR_motor_init();                  // 릴레이·TB6612FNG·스위치 1/2 핀 초기화
void LR_motor_update();                // 스위치 요청 기반 3초 정·역회전 및 릴레이 안전 제어 (논블로킹)

// serial.cpp 모듈 함수 선언
void tx_char(char txChar);
void tx_str(const char *txStr, int len);
void Printf(const char *fmt, ...);
char rx_char();
void serial_send_packet(uint8_t cmd, const uint8_t *data, uint8_t len);
void print_volume();
void print_temp();
void print_humi();
void print_dist();
void print_bringt();
bool serial_boot_check();
void serial_init();
void serial_update();                               // 스위치 4 모드 전환 처리 및 수신 패킷 FSM 디코딩 (논블로킹)

// interrupt.cpp 모듈 함수 선언
void interrupt_init();                                                  // 스위치 1~4 인터럽트 일괄 활성화 (setup 마지막에 호출)