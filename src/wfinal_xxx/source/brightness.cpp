/*
 * brightness.cpp - 조도센서(CDS) 값에 따른 단색 LED ON/OFF 제어
 *
 * link.h 핀 연계
 *   - PIN_CDS : A1 (조도센서 전압 분배 입력, 0 ~ 1023)
 *   - PIN_LED : A3 (단색 LED 출력, Active Low -> LOW일 때 점등)
 */

#include "../header/link.h"

// brightness.cpp 설정 상수
const int CDS_THRESHOLD = 300;               // 어두움 판별 기준값 (300 이하이면 ON)
const int LED_ON = LOW;                      // Active Low 회로이므로 LOW가 켜짐
const int LED_OFF = HIGH;                    // Active Low 회로이므로 HIGH가 꺼짐
const unsigned long CDS_INTERVAL_MS = 100UL; // 조도센서 측정 간격 (100ms)

// 논블로킹(millis) 타이밍 관리 변수 및 최근 조도 ADC 저장 변수
unsigned long g_last_cds_ms = 0;
int g_last_cds_adc = 0;

// setup()에서 한 번 호출하는 초기화 함수 (link.h에 선언됨)
void brightness_init()
{
    // 출력 모드로 바꾸기 전에 OFF 값을 먼저 써서 전원 인가 직후 순간 점등 방지
    digitalWrite(PIN_LED, LED_OFF);
    pinMode(PIN_LED, OUTPUT);

    g_last_cds_adc = analogRead(PIN_CDS);
}

// loop()에서 계속 호출하는 갱신 함수 (link.h에 선언됨)
void brightness_update()
{
    unsigned long now_ms = millis();

    // 1. 측정 주기(100ms)가 아직 되지 않았으면 바로 복귀
    if (now_ms - g_last_cds_ms < CDS_INTERVAL_MS)
    {
        return;
    }
    g_last_cds_ms = now_ms;

    // 2. 조도센서 아날로그 값 읽기 (0 ~ 1023, 밝을수록 값이 커짐)
    int adc = analogRead(PIN_CDS);
    g_last_cds_adc = adc;

    // 3. 300 이하이면 LED ON, 300 초과이면 LED OFF
    if (adc <= CDS_THRESHOLD)
    {
        digitalWrite(PIN_LED, LED_ON);
    }
    else
    {
        digitalWrite(PIN_LED, LED_OFF);
    }
}

// STATUS/개별 출력용 최근 조도 ADC 값 반환 (0 ~ 1023)
int brightness_get_cds()
{
    return g_last_cds_adc;
}

bool brightness_boot_check()
{
    int adc = analogRead(PIN_CDS);
    g_last_cds_adc = adc;

    return (adc > 0 && adc < 1023);
}