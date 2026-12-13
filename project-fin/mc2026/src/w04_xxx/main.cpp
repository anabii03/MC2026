#include <Arduino.h>
#include <avr/interrupt.h>
#include <string.h>

const int First_LED_PIN = 2; // 첫 번째 LED 핀 번호가 2임.
const int LED_COUNT = 8;     // LED 개수는 8개임.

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

void tx_char(char txChar) {
  while (!(UCSR0A & (1 << UDRE0)))
    ; // 보낼 수 있을 때 까지 계속 확인
  UDR0 = txChar;
}

void tx_str(char* txStr, int len) {
  for (int i = 0; i < len; i++) {
    tx_char(txStr[i]);
  }
}

void Myprintf(const char* fmt, ...) {
  char text[96];
  va_list args;

  va_start(args, fmt);
  vsnprintf(text, sizeof(text), fmt, args);
  va_end(args);

  tx_str(text, strlen(text));
}

void led_all_on_off(int count) {
  for (int i = 0; i < count; i++) {
    led_write(ALL_on);
    delay(300);
    led_write(ALL_off);
    delay(300);
  }
}

void LED_shift(int count) // led를 shift 점등 함수, count만큼 반복
{
  byte value = 0x01;

  for (int j = 0; j < count; j++) // count만큼 반복
  {
    for (int i = 0; i < LED_COUNT; i++) {
      if (j > 0 && i == 0) {
        continue; // 2번째 반복부터는 i가 0일 때 건너뜀 (LED 점등이 겹치지 않도록)
      }
      led_write(value << i); // LED 점등
      delay(80);             // delay_time 만큼 대기
    }

    for (int i = LED_COUNT - 2; i >= 0; i--) {
      led_write(value << i); // LED 점등
      delay(80);             // delay_time 만큼 대기
    }

    led_write(ALL_off); // LED 모두 끄기
    delay(80);          // delay_time 만큼 대기
  }
}

void LED_alternate(byte pattern, int count) // led를 alternate 점등 함수, count만큼 반복
{
  for (int j = 0; j < count; j++) // count만큼 반복
  {
    led_write(0xAA); // 10101010 점등
    delay(300);
    led_write(0x55); // 01010101 점등
    delay(300);
  }
}

const byte STX = '<'; // 자료 : 0x02
const byte ETX = '>'; // 자료 : 0x03
const byte SEP = '|'; // 분류를 위한 자료.

const byte CMD_ALL_ON_OFF = '1'; // 자료 0x01
const byte CMD_ALR = '2';        // 자료 0x02
const byte CMD_SHIFT = '4';      // 자료 0x04

// 0 : 보통, 1 : 자료 수신, 2 : 끝 기다림
int decode = 0;
byte command = 0;
byte data = 0;
bool ready = false;
int work = 0;

byte asciiToHex(byte c) {
  if (c >= '0' && c <= '9')
    return c - '0';
  if (c >= 'A' && c <= 'F')
    return c - 'A' + 10;
  if (c >= 'a' && c <= 'f')
    return c - 'a' + 10;
}

void rx_decode() {
  // 패킷 하나가 완성되면 정지, 나머지는 실행이 끝난 뒤 버퍼에서 이어 읽음
  while (Serial.available() > 0 && !ready) {
    byte c = Serial.read();

    if (decode == 0) {
      if (c == STX) {
        decode = 1;
      }
    } else if (decode == 1) {
      if (c == SEP) {
        work++;
        if (work >= 3)
          work = 0;
      } else {
        byte hex_c = asciiToHex(c);
        if (work == 1) {
          if (command == 0)
            command |= hex_c; // 한 바이트를 명령으로 저장
          else {
            command = command << 4;
            command |= hex_c;
          }
        } else if (work == 2)
          if (data == 0)
            data |= hex_c; // 한 바이트를 명령으로 저장
          else {
            data = data << 4;
            data |= hex_c;
          }
      }
      if (work == 0)
        decode = 2;
    } else {
      if (c == ETX) {
        ready = true;
      } // 끝 표시면 실행 준비
      else {
        Myprintf("RX ERROR\n");
      }

      decode = 0; // 어느쪽이든 보통 상태로 변화
    }
  }
}

void run_command(byte cd, byte data) {
  if (cd == CMD_ALL_ON_OFF) {
    Myprintf("CMD 1 : LED ALL ON OFF\n");
    led_all_on_off(int(data));
  } else if (cd == CMD_ALR) {
    Myprintf("CMD 2 : LED ALTERNATING\n");
    LED_alternate(data, 3);
  } else if (cd == CMD_SHIFT) {
    Myprintf("CMD 4 : LED SHIFT\n");
    LED_shift(int(data));
  } else {
    Myprintf("Invalid cammand %c\n", cd);
  }
}

void setup() {
  for (int i = 0; i < LED_COUNT; i++) // LED의 개수만큼 반복하여 하나씩 핀 모드 설정
  {
    pinMode(First_LED_PIN + i, OUTPUT); // LED의 시작 핀 부터 하나씩 OUTPUT으로 설정.
  }

  led_write(ALL_off);
  Serial.begin(9600);
}

void loop() {
  rx_decode();

  if (ready) {
    run_command(command, data);

    ready = false;
    command = 0;
    data = 0;
    led_write(ALL_off);
  }
}
