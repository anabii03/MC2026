/*
 * distance.cpp - 온습도 보정 -> 초음파 거리 계산 -> 거리의 역순으로 NeoPixel 16단계 표시
 *
 * link.h 핀 연계
 *   - PIN_DHT      : A4  (DHT22 S)
 *   - PIN_NEOPIXEL : D6  (NeoPixel IN)
 *   - PIN_ECHO     : D11 (HC-SR04 Echo)
 *   - PIN_TRIG     : D12 (HC-SR04 TRIG)
 */

#include "../header/link.h"

// distance.cpp 설정 상수
const int NEO_COUNT = 16;                              // NeoPixel 링 LED 개수 (0 ~ 15번)
const int RED_MAX_IDX = 4;                             // 빨간불 구간 상한 인덱스 (0 ~ 4번: 빨간색)
const int GREEN_MIN_IDX = 11;                          // 초록불 구간 하한 인덱스 (11 ~ 15번: 초록색)
const uint8_t NEO_BRIGHTNESS = 32;                     // LED 밝기 (0 ~ 255, 소비전류와 눈부심 방지)
const unsigned long DHT_INTERVAL_MS = 2000UL;          // DHT22 최소 측정 간격 (2초)
const unsigned long US_INTERVAL_MS = 100UL;            // 초음파 측정 간격 (100ms, 잔향 간섭 방지)
const unsigned long US_TIMEOUT_US = 25000UL;           // Echo 최대 대기 시간 (약 4.3m 초과 시 포기)
const float MAX_RANGE_CM = 400.0f;                     // 표시 기준 최대 거리 (4m = 400cm)
const float STEP_CM = MAX_RANGE_CM / (float)NEO_COUNT; // 1칸당 거리 = 25cm

// 센서 및 NeoPixel 객체 (link.h의 PIN_DHT=A4, PIN_NEOPIXEL=D6 참조)
DHT dht(PIN_DHT, DHT22);
Adafruit_NeoPixel ring(NEO_COUNT, PIN_NEOPIXEL, NEO_GRBW + NEO_KHZ800);

// DHT22 첫 측정 전이나 읽기 실패 시 사용할 기본 온습도값
float g_temp_c = 20.0f;
float g_humi_pct = 50.0f;

// 초음파 최근 측정 거리 전역 변수 (cm, 미측정·타임아웃 시 -1.0f)
float g_dist_cm = -1.0f;

// 논블로킹(millis) 타이밍 관리 변수 및 이전 LED 상태 저장 변수
unsigned long g_last_dht_ms = 0;
unsigned long g_last_us_ms = 0;
int g_prev_start_idx = -1;

// 2초마다 DHT22(PIN_DHT: A4)에서 온도와 습도를 읽어 변수 갱신
void update_dht(unsigned long now_ms)
{
    if (now_ms - g_last_dht_ms < DHT_INTERVAL_MS)
    {
        return;
    }
    g_last_dht_ms = now_ms;

    float humi = dht.readHumidity();
    float temp = dht.readTemperature();

    // 읽기에 실패(NAN)하지 않았을 때만 정상값으로 덮어씀
    if (!isnan(temp) && !isnan(humi))
    {
        g_temp_c = temp;
        g_humi_pct = humi;
    }
}

// 온습도로 보정한 음속을 적용해 초음파 센서(PIN_TRIG: D12, PIN_ECHO: D11) 거리(cm) 계산
float measure_distance_cm()
{
    // Trig 핀(D12)에 10us HIGH 펄스를 주어 40kHz 초음파 발사
    digitalWrite(PIN_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(PIN_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(PIN_TRIG, LOW);

    // Echo 핀(D11)이 HIGH로 유지된 왕복 시간(us) 측정
    unsigned long duration_us = pulseIn(PIN_ECHO, HIGH, US_TIMEOUT_US);
    if (duration_us == 0)
    {
        // 제한 시간 안에 반사파가 돌아오지 않음
        return -1.0f;
    }

    // 온습도 보정 음속 공식 (단위: m/s)
    float sound_speed = 331.3f + (0.606f * g_temp_c) + (0.0124f * g_humi_pct);

    // 거리(cm) = 왕복시간(us) * 음속(m/s) / 10000(단위변환) / 2(편도)
    return ((float)duration_us * sound_speed) / 20000.0f;
}

// LED 번호(0 ~ 15)에 따라 지정된 색상 반환 (Color 순서: R, G, B, W)
uint32_t get_index_color(int idx)
{
    if (idx >= GREEN_MIN_IDX)
    {
        // 15 ~ 11번: 초록색
        return ring.Color(0, NEO_BRIGHTNESS, 0, 0);
    }
    else if (idx > RED_MAX_IDX)
    {
        // 10 ~ 5번: 하얀색 (RGBW 링의 전용 W 채널 사용)
        return ring.Color(0, 0, 0, NEO_BRIGHTNESS);
    }
    else
    {
        // 4 ~ 0번: 빨간색
        return ring.Color(NEO_BRIGHTNESS, 0, 0, 0);
    }
}

// 0부터 15번까지 순차적으로 NeoPixel(PIN_NEOPIXEL: D6) LED를 누적 점등
void render_neopixel(int start_idx)
{
    // 이전과 표시 단계가 같으면 show()를 생략해 인터럽트(서보·부저) 간섭 최소화
    if (start_idx == g_prev_start_idx)
    {
        return;
    }
    g_prev_start_idx = start_idx;

    for (int i = NEO_COUNT - 1; i >= 0; i--)
    {
        // 거리가 가까워질수록 start_idx가 15 -> 0으로 작아지므로 켜지는 LED가 늘어남
        if (i >= start_idx)
        {
            ring.setPixelColor((uint16_t)(15 - i), get_index_color(start_idx)); // 켜기
        }
        else
        {
            ring.setPixelColor((uint16_t)(15 - i), 0); // 소등
        }
    }
    ring.show(); // 설정한 색상을 실제 NeoPixel 링으로 전송
}

// setup()에서 한 번 호출하는 초기화 함수 (link.h에 선언됨)
void distance_init()
{
    pinMode(PIN_TRIG, OUTPUT);
    pinMode(PIN_ECHO, INPUT);
    digitalWrite(PIN_TRIG, LOW);

    g_dist_cm = -1.0f;

    dht.begin();

    ring.begin();
    ring.clear();
    ring.show();
    g_prev_start_idx = NEO_COUNT; // 초기 상태: 전체 소등 (16)
}

// loop()에서 계속 호출하는 갱신 함수 (link.h에 선언됨)
void distance_update()
{
    unsigned long now_ms = millis();

    // 1. 온습도 주기적 갱신 (2초마다)
    update_dht(now_ms);

    // 2. 초음파 측정 주기 확인 (100ms마다)
    if (now_ms - g_last_us_ms < US_INTERVAL_MS)
    {
        return;
    }
    g_last_us_ms = now_ms;

    // 3. 거리 측정 및 최근 거리 전역 변수 갱신
    float distance_cm = measure_distance_cm();
    g_dist_cm = distance_cm;

    // 4. 측정 거리를 0 ~ 15 인덱스로 변환 (16 = 전체 소등)
    int start_idx = NEO_COUNT;
    if (distance_cm <= 0.0f)
    {
        // 측정 불가/타임아웃(0cm) 시 직전 표시 구간으로 초근접·원거리 판별
        if (g_prev_start_idx >= 0 && g_prev_start_idx <= RED_MAX_IDX)
        {
            // 직전이 빨간불 구간(0 ~ 4)이었으면 초근접으로 판단 -> 전부 켜짐(빨간색)
            start_idx = 0;
        }
        else if (g_prev_start_idx >= GREEN_MIN_IDX)
        {
            // 직전이 초록불 구간(11 ~ 15) 또는 소등(16)이었으면 원거리로 판단 -> 전부 꺼짐
            start_idx = NEO_COUNT;
        }
        else
        {
            // 직전이 하얀불 구간(5 ~ 10)에서 측정이 끊긴 경우 전체 소등
            start_idx = NEO_COUNT;
        }
    }
    else if (distance_cm < MAX_RANGE_CM)
    {
        // 25cm 간격으로 나누어 375~400cm -> 15, ..., 0~25cm -> 0으로 매핑
        start_idx = (int)(distance_cm / STEP_CM);

        // 부동소수점 경계값 보정
        if (start_idx < 0)
        {
            start_idx = 0;
        }
        else if (start_idx >= NEO_COUNT)
        {
            start_idx = NEO_COUNT - 1;
        }
    }

    // 5. 계산된 단계에 맞게 NeoPixel 출력
    render_neopixel(start_idx);
}

// STATUS/개별 출력용 최근 온도 반환 (섭씨)
float distance_get_temp()
{
    return g_temp_c;
}

// STATUS/개별 출력용 최근 습도 반환 (%)
float distance_get_humi()
{
    return g_humi_pct;
}

// 개별 출력용 최근 거리 반환 (cm)
float distance_get_dist()
{
    return g_dist_cm;
}

// 부팅 시 DHT22 온습도센서와 HC-SR04 초음파센서 정상 동작 점검
bool distance_boot_check()
{
    // 1. DHT22 전원 인가 후 안정화 대기 및 최대 2회 읽기 시도
    bool dht_ok = false;
    delay(1500);

    for (int i = 0; i < 2; i++)
    {
        float humi = dht.readHumidity();
        float temp = dht.readTemperature();

        if (!isnan(temp) && !isnan(humi))
        {
            g_temp_c = temp;
            g_humi_pct = humi;
            g_last_dht_ms = millis();
            dht_ok = true;
            break;
        }

        if (i == 0)
        {
            delay(2000);
        }
    }

    // 2. HC-SR04 Echo 핀 고착 여부 확인 및 최대 3회 반사파 수신 테스트
    bool us_ok = false;
    if (digitalRead(PIN_ECHO) == LOW)
    {
        for (int i = 0; i < 3; i++)
        {
            float dist = measure_distance_cm();
            if (dist >= 0.0f)
            {
                g_dist_cm = dist;
                g_last_us_ms = millis();
                us_ok = true;
                break;
            }
            delay(60);
        }
    }

    return dht_ok && us_ok;
}