#include <Arduino.h>
#include <avr/interrupt.h>

const int First_LED_PIN = 2; // 첫 번째 LED 핀 번호가 2임.
const int LED_COUNT = 8;     // LED 개수는 8개임.

const int SW_PIN_1 = 10; // 첫 번째 스위치 핀 번호가 10(PB2)-PCINT2임.
const int SW_PIN_2 = 11; // 두 번째 스위치 핀 번호가 11(PB3)-PCINT3임.
const int SW_PIN_3 = 12; // 세 번째 스위치 핀 번호가 12(PB4)-PCINT4임.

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

volatile byte sw_event = 0;            // 스위치 이벤트를 저장하는 변수
volatile unsigned long last_press = 0; // 마지막 스위치 눌림 시간을 저장하는 변수

// 스위치를 눌렀다가 떨어질 때 그 공간에 남아있던 전자기파로 인해
// 짧은 시간동안 계속 interrupt가 발생하는 채터링 발생

// Input Pullup이기에 아무것도 누르지 않은 상황에서는 세 비트가 1이므로 00011100 = 0x1C
volatile byte prev_pb = 0x1C;

// PCINT0의 그룹(PortB)은 어느 핀이 바뀌어도 PCINT0의 ISR 하나가 불림
// 누를 때, 땔 때 모두 발생하기에 직접 구분하여야 함.
ISR(PCINT0_vect) {
  byte now =
      PINB & 0x1C; // 현재 PortB의 상태를 읽어옴. (PB2, PB3, PB4만 필요하므로 0x1C와 AND 연산)
  byte fell = prev_pb & ~now; // 눌린 스위치(1->0)만 추출
  prev_pb = now;              // 현재 상태를 prev_pb에 저장

  if (millis() - last_press < 200) {
    return; // 200ms 이내에 눌린 경우는 무시 (채터링 방지)
  }
  last_press = millis(); // 마지막 스위치 눌림 시간을 현재 시간으로 갱신

  if (fell & 0x04) // SW1이 눌린 경우
  {
    sw_event |= 0x01; // sw_event의 첫 번째 비트를 1로 설정
  }
  if (fell & 0x08) // SW2가 눌린 경우
  {
    sw_event |= 0x02; // sw_event의 두 번째 비트를 1로 설정
  }
  if (fell & 0x10) // SW3이 눌린 경우
  {
    sw_event |= 0x04; // sw_event의 세 번째 비트를 1로 설정
  }
}

// 화면 계산에서 delay를 사용하지 않으므로, "몇 번째 화면인가"만 받아서 모양을 돌려줌.

// 왕복 shift
byte frame_shift(int s) {
  int n = s % 14; // 0~13까지 반복
  int i = n;

  if (n >= 8) {
    i = 14 - n; // 8~13이면 6~1로 변환
  }

  return 1 << i; // 1을 i번 shift하여 해당 LED만 켬
}

// 교대 점멸
byte frame_alt(int s, byte bits = 0xAA) {
  if (s % 2 == 0) {
    return bits; // 짝수 번째 화면이면 10101010
  } else {
    return ~bits; // 홀수 번째 화면이면 01010101
  }
}

// 지금 무슨 동작을 하고 있는지
const byte TASK_DEFAULT = 0; // 기본 상태
const byte TASK_SW1 = 1;     // sw1을 누를 시 변경되는 동작
const byte TASK_GO_SLOW = 2; // 주기 증가
const byte TASK_GO_FAST = 3; // 주기 감소

// const byte TASK_A1 = 1;   // Alt 1 점멸
// const byte TASK_A2 = 2;     // Alt 2 점멸
// const byte TASK_SHIFT = 3;   // 왕복 shift

// 각 동작의 마지막 화면 수 ( 마지막 + 1 은 첫 LED로)
int DEFAULT_STEPS = 2; // 기본 화면은 켜짐/꺼짐

byte task_swupdate = TASK_DEFAULT; // sw1을 누를 시 변경되는 동작
byte task = TASK_DEFAULT;          // 현재 동작을 저장하는 변수
int step = 0;                      // 현재 화면에 떠 있는 화면 번호
int interval = 300;                // 화면 유지 시간 (ms)

int step_save[4] = {
    0,
};

unsigned long last_frame = 0; // 마지막 화면(지금 화면)을 띄운 시간

// 화면에 떠 있어야 할 모양
void draw_frame() {
  if (task_swupdate == TASK_DEFAULT) {
    DEFAULT_STEPS = 2;
    led_write(frame_alt(step)); // step에 맞는 LED 출력
  } else if (task_swupdate == 1) {
    led_write(frame_alt(step, 0xF0)); // step에 맞는 LED 출력
  } else if (task_swupdate == 2)      // 교대 점멸 시행
  {
    led_write(frame_alt(step, 0xc3)); // step에 맞는 LED 출력
  } else if (task_swupdate == 3)      // 교차 점멸 시행
  {
    DEFAULT_STEPS = 14;
    led_write(frame_shift(step)); // step에 맞는 LED 출력
  }
}

int time_save[4] = {interval, interval, interval, interval};

void task_start() {
  if (task == TASK_SW1) // 왕복 점멸 시행
  {
    step_save[(int)task_swupdate] = step;
    unsigned long used = millis() - last_frame;
    int left = interval - (int)used;
    time_save[(int)task_swupdate] = left;
    task_swupdate++;
    if (task_swupdate > 3) {
      task_swupdate = TASK_DEFAULT;
    }
    step = step_save[(int)task_swupdate];
    time_save[(int)task_swupdate] = left;
  } else if (task == TASK_GO_SLOW) {
    interval += 50;
    if (interval > 500)
      interval = 100;
  } else if (task == TASK_GO_FAST) {
    interval -= 50;
    if (interval < 100)
      interval = 500;
  }
}

bool task_finished() {
  if (task == TASK_SW1) {
    return true;
  }
  if (task == TASK_GO_SLOW) // 주기 증가가 시행 되었을 시
  {
    return true;
  }
  if (task == TASK_GO_FAST) // 주기 감소가 시행 되었을 시
  {
    return true;
  }

  return false;
}

// 중단된 동작을 쌓아두는 스택
// CPU가 ISR에 들어갈 때 복귀 주소와 레지스터를 스택에 쌓는 것과 같음.
// 화면 번호 뿐만 아니라 "그 화면에 더 떠 있어야 할 시간"까지 함께 보관
const int STACK_MAX = 4;

byte stack_task[STACK_MAX];
int stack_left[STACK_MAX]; // 남은 시간(ms)
int stack_top = 0;

void push_task() {
  if (stack_top >= STACK_MAX) {
    return;
  } // 넘치면 더 쌓지 않음.

  // 지금 화면이 떠 있던 시간을 빼서 앞으로 더 떠 있어야 할 시간을 구함.
  unsigned long used = millis() - last_frame;
  int left = interval - (int)used;
  if (left < 0) {
    left = 0;
  }

  stack_task[stack_top] = task;
  stack_left[stack_top] = left;
  stack_top++;
}

// task 종료 후 가장 최근의 것부터 꺼내서 이어서 실행
void restore_task() {
  int left;

  if (stack_top > 0) {
    stack_top--;
    task = stack_task[stack_top];
    left = stack_left[stack_top];
  } else {
    task = TASK_DEFAULT;
    left = interval;
  }

  draw_frame(); // 중단될 때 떠 있던 화면 그대로 되살림.

  // 남은 시간 만큼만 더 유지되도록 시작 시간을 과거로 당김.
  last_frame = millis() - (unsigned long)(interval - left);
}

void setup() {
  for (int i = 0; i < LED_COUNT; i++) // LED의 개수만큼 반복하여 하나씩 핀 모드 설정
  {
    pinMode(First_LED_PIN + i, OUTPUT); // LED의 시작 핀 부터 하나씩 OUTPUT으로 설정.
  }

  pinMode(SW_PIN_1, INPUT_PULLUP);
  pinMode(SW_PIN_2, INPUT_PULLUP);
  pinMode(SW_PIN_3, INPUT_PULLUP);

  // PCINT는 Arduino 함수가 없어 레지스터 직접 설정
  PCICR = PCICR | (1 << PCIE0);   // PORTB 그룹 사용
  PCMSK0 = PCMSK0 | (1 << PCINT2) // PB2 감시
           | (1 << PCINT3)        // PB3 감시
           | (1 << PCINT4);       // PB4 감시

  draw_frame();
  last_frame = millis();
}

// delay 존재 X, loop는 계속 돌면서
//  1) 스위치 이벤트가 왔는지 보고
//  2) 화면 바꿀 시간이 됐는지 확인

void loop() {
  noInterrupts(); // flag를 읽고 비우는 동안 interrupt를 잠시 막기 위함.

  byte event = sw_event; // sw_event를 읽어옴
  sw_event = 0;

  interrupts();

  if (event != 0) {
    push_task();

    if (event & 0x01) {
      task = TASK_SW1;
    }
    if (event & 0x02) {
      task = TASK_GO_SLOW;
    }
    if (event & 0x04) {
      task = TASK_GO_FAST;
    }

    task_start(); // 기다리지 않고 바로 첫 화면 부터
    draw_frame();
    last_frame = millis();
    return;
  }

  // 시간이 됐을 때만 다음 화면으로 넘어감
  if (millis() - last_frame >= (unsigned long)interval) {
    if (task_finished()) {
      restore_task(); // 끝났으면 쉬는 화면 없이 바로 복귀
      return;
    }
    step++;

    if (task == TASK_DEFAULT && step >= DEFAULT_STEPS) {
      step = 0;
    }

    draw_frame();
    last_frame = millis();
  }
}
