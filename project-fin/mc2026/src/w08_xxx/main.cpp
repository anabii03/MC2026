#include <Arduino.h>
#include <DHT.h>

const int DHT_PIN = A5; // DHT 센서 핀 번호

DHT dht(DHT_PIN, DHT22); // DHT22 센서 객체 생성

void setup() {
  Serial.begin(9600);
  dht.begin(); // DHT 센서 초기화
  Serial.println("DHT22 Start");
}

void loop() {
  delay(2000); // 2초 간격으로 측정

  float humi = dht.readHumidity();    // 습도 측정(%)
  float temp = dht.readTemperature(); // 온도 측정(°C)

  if (isnan(humi) || isnan(temp)) {
    Serial.println("read failed!");
    return;
  }

  Serial.print("Humidity: ");
  Serial.print(humi, 1);
  Serial.print(" %\t");
  Serial.print("Temperature: ");
  Serial.print(temp, 1);
  Serial.println(" C");
}
