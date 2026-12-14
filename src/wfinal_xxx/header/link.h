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
const uint8_t PROTO_STX = 0x02U;               // 프레임 시작 바이트 (STX)
const uint8_t PROTO_ETX = 0x03U;               // 프레임 종료 바이트 (ETX)
const uint8_t PROTO_MAX_LEN = 16U;             // DATA 최대 길이 (16바이트)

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
void distance_init();                  // 온습도·초음파·NeoPixel 초기화
void distance_update();                // 주기적 측정 및 NeoPixel 갱신 (논블로킹)
float distance_get_temp();             // STATUS/개별 출력용 최근 온도 반환 (섭씨)
float distance_get_humi();             // STATUS/개별 출력용 최근 습도 반환 (%)
float distance_get_dist();             // 개별 출력용 최근 거리 반환 (cm)

// bringtness.cpp 모듈 함수 선언
void brightness_init();                // 조도센서·단색 LED 초기화
void brightness_update();              // 주기적 조도 측정 및 LED 제어 (논블로킹)
int brightness_get_cds();              // STATUS/개별 출력용 최근 조도 ADC 값 반환 (0 ~ 1023)

// sound.cpp 모듈 함수 선언
void sound_init();                          // 부저·서보·가변저항·우측 스위치 핀 초기화
void sound_update();                        // 가변저항 연동 음량·서보 제어 및 스위치 채터링 보정 (논블로킹)
void sound_set_input_mode(int mode);        // 볼륨 입력 모드 변경 (ADC <-> Serial)
void sound_set_serial_volume(uint8_t vol);  // 시리얼 모드에서 볼륨(0 ~ 100%) 및 서보 각도 반영
uint8_t sound_get_volume();                 // STATUS/개별 출력용 현재 볼륨(0 ~ 100%, 1바이트) 반환

// LR_motor.cpp 모듈 함수 선언
void LR_motor_init();                  // 릴레이·TB6612FNG·스위치 1/2 핀 초기화
void LR_motor_update();                // 스위치 요청 기반 3초 정·역회전 및 릴레이 안전 제어 (논블로킹)

// serial.cpp 모듈 함수 선언
void tx_char(char txChar);                                              // 시리얼 1바이트 송신 (Serial.write)
void tx_str(const char *txStr, int len);                                // 시리얼 바이트 스트림 송신
void Printf(const char *fmt, ...);                                      // 서식 문자열 시리얼 출력
char rx_char();                                                         // 시리얼 1바이트 수신 (Serial.available() 확인 후 호출)
void serial_send_packet(uint8_t cmd, const uint8_t *data, uint8_t len); // 바이너리 프로토콜 프레임 송신
void print_volume();                                                    // '1': 볼륨 단독 출력
void print_temp();                                                      // '2': 온도 단독 출력
void print_humi();                                                      // '3': 습도 단독 출력
void print_dist();                                                      // '4': 거리 단독 출력
void print_bringt();                                                    // '5': 조도 단독 출력
void serial_init();                                                     // 시리얼 초기화(9600 bps), BOOT/STATUS 전송 및 초기 모드 출력
void serial_update();                                                   // 스위치 4 모드 전환 처리 및 수신 패킷 FSM 디코딩 (논블로킹)

// interrupt.cpp 모듈 함수 선언
void interrupt_init();                                                  // 스위치 1~4 인터럽트 일괄 활성화 (setup 마지막에 호출)