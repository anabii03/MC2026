#include <Arduino.h>
#include "Buzzer.h"

const int TRIG_PIN = A4; // 초음파 센서 TRIG 핀 번호 (A4)
const int ECHO_PIN = 12; // 초음파 센서 ECHO 핀 번호 (D12)

const unsigned long TIMEOUT_US = 25000; // 최대 측정 거리 : 약 4.3m (25,000us)

void setup() {
  Serial.begin(9600);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW); // TRIG 핀 초기화
  Serial.println("HC_SR04 Start");

  buzzer_setup(); // 부저 초기화
}

void loop() {
  // 1. TRIG 핀에 10us 동안 HIGH 신호를 출력
  digitalWrite(TRIG_PIN, LOW);  // TRIG 핀 LOW
  delayMicroseconds(2);         // 2us 대기
  digitalWrite(TRIG_PIN, HIGH); // TRIG 핀 HIGH
  delayMicroseconds(10);        // 10us 대기
  digitalWrite(TRIG_PIN, LOW);  // TRIG 핀 LOW

  // 3. ECHO 핀에서 HIGH 신호가 들어올 때까지 대기
  unsigned long t = pulseIn(ECHO_PIN, HIGH, TIMEOUT_US);
  // ECHO 핀에서 HIGH 신호가 들어올 때까지의 시간 측정 (단위: 마이크로초)

  if (t == 0) {
    Serial.println("out of range"); // 측정 범위를 벗어난 경우
    stop();                         // 부저 정지
  } else {
    float distance = t / 58.0; // 거리 계산 (단위: cm)

    Serial.print("Echo : ");
    Serial.print(t); // ECHO 핀에서 HIGH 신호가 들어올 때까지 걸린 시간 출력 (단위: 마이크로초)
    Serial.print(" us distance : ");
    Serial.print(distance, 1); // 계산된 거리 출력 (단위: cm)
    Serial.println(" cm");

    buzzer_LOOP(distance); // 거리 값에 따라 부저 제어
  }
}
