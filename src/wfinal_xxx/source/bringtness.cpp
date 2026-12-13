#include "../header/link.h"

// 이 파일 내부에서만 사용하는 설정 상수
static const int CDS_THRESHOLD = 300;             // 어두움 판별 기준값 (100 이하이면 ON)
static const int LED_ON = LOW;                    // Active Low 회로이므로 LOW가 켜짐
static const int LED_OFF = HIGH;                  // Active Low 회로이므로 HIGH가 꺼짐
static const unsigned long CDS_INTERVAL_MS = 100UL; // 조도센서 측정 간격 (100ms)

// 논블로킹(millis) 타이밍 관리 변수
static unsigned long g_last_cds_ms = 0;

// setup()에서 한 번 호출하는 초기화 함수 (link.h에 선언됨)
void brightness_init()
{
    // 출력 모드로 바꾸기 전에 OFF 값을 먼저 써서 전원 인가 직후 순간 점등 방지
    digitalWrite(PIN_LED, LED_OFF);
    pinMode(PIN_LED, OUTPUT);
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

    // 3. 100 이하이면 LED ON, 100 초과이면 LED OFF
    if (adc <= CDS_THRESHOLD)
    {
        digitalWrite(PIN_LED, LED_ON);
    }
    else
    {
        digitalWrite(PIN_LED, LED_OFF);
    }
}