/*
 * serial.cpp - 교안 기반 Serial.write/read 프로토콜 통신, 부팅 점검, 개별 센서 조회 및 SW4 입력 모드 전환
 *
 * 프로토콜 프레임 형식
 *   - <CMD|LEN|DATA> 또는 <|CMD|LEN|DATA|> (LEN: 문자열 "0" ~ "16", DATA: 0 ~ 16B)
 *   - 길이 0 명령 단축 형식: <1>, <|1|>, <1|0|0>, <|1|0|0|> 지원
 *   - 명령어 코드(1B)
 *       0x01 : CMD_BOOT         (부팅 점검 -> System ON / System Error)
 *       0x02 : CMD_STATUS       (볼륨·온도·습도·조도 7바이트 패킹 후 텍스트 일괄 출력)
 *       'V'  : CMD_VOL          (시리얼 모드 볼륨 설정, DATA 문자열: "0" ~ "100", 예: <V|2|50>, <|V|3|100|>)
 *       '1'  : CMD_PRINT_VOL    (print_volume() -> volume : data%\n)
 *       '2'  : CMD_PRINT_TEMP   (print_temp()   -> Temperature : data/10 C\n)
 *       '3'  : CMD_PRINT_HUMI   (print_humi()   -> Humidity : data/10%\n)
 *       '4'  : CMD_PRINT_DIST   (print_dist()   -> distance : datacm\n)
 *       '5'  : CMD_PRINT_BRINGT (print_bringt() -> CDS : data\n)
 */

#include "../header/interrupt.h"

// 수신 패킷 FSM 상태 코드
const int RX_STATE_WAIT_STX = 0;       // STX('<') 대기
const int RX_STATE_CMD = 1;            // COMMAND 1바이트 수신 (선행 '|' 1회 허용)
const int RX_STATE_AFTER_CMD = 2;      // COMMAND 직후 구분자('|') 또는 ETX('>') 판별
const int RX_STATE_LEN = 3;            // LENGTH 문자열("0" ~ "16") 수신 및 숫자 변환
const int RX_STATE_NULL_DATA = 4;      // LENGTH == 0일 때 NULL('0'), 후행 '|', ETX('>') 대기
const int RX_STATE_AFTER_NULL = 5;     // LENGTH == 0의 '0' 수신 후 후행 '|' 또는 ETX('>') 대기
const int RX_STATE_DATA = 6;           // DATA 수신 (ETX('>') 또는 후행 '|' 도착 시 길이 일치 검증)
const int RX_STATE_ETX = 7;            // 후행 '|' 직후 ETX('>') 검증

// 수신 패킷 FSM 상태 변수 (명령 1B, 길이 "0"~"16", 데이터 최대 16B)
int g_rx_state = RX_STATE_WAIT_STX;
uint8_t g_rx_cmd = 0;
uint8_t g_rx_len = 0;
uint16_t g_rx_len_val = 0;             // 문자열로 들어오는 LENGTH 누적 계산값
uint8_t g_rx_len_digits = 0;           // 수신된 LENGTH 숫자 자릿수
uint8_t g_rx_idx = 0;                  // 실제 수신된 DATA 바이트 수
bool g_rx_lead_delim = false;          // STX('<') 직후 선행 '|' 사용 여부
bool g_rx_data_overflow = false;       // 실제 입력 바이트가 지정 길이(g_rx_len)를 초과했는지 여부
uint8_t g_rx_data[PROTO_MAX_LEN];
bool g_rx_ready = false;               // 완성된 패킷 1개 대기 여부

// 현재 볼륨 입력 모드 상태 (기본값: 가변저항 ADC)
int g_serial_input_mode = VOLUME_MODE_ADC;

// 한 바이트 송신 (교안 Serial.write 버전)
void tx_char(char txChar)
{
    Serial.write((uint8_t)txChar);
}

// 바이트 스트림 송신 (tx_char를 len번 호출)
void tx_str(const char *txStr, int len)
{
    for (int i = 0; i < len; i++)
    {
        tx_char(txStr[i]);
    }
}

// 나만의 printf (vsnprintf로 서식 문자열을 만든 뒤 tx_str로 송신)
void Printf(const char *fmt, ...)
{
    char text[96];
    va_list args;

    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);

    tx_str(text, (int)strlen(text));
}

// 한 바이트 수신 (논블로킹 유지를 위해 Serial.available() > 0 확인 후 호출)
char rx_char()
{
    return (char)Serial.read();
}

// 프로토콜 프레임 송신: | STX(1B) | CMD(1B) | LEN(1B) | DATA(0~16B) | ETX(1B) |
void serial_send_packet(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    if (len > PROTO_MAX_LEN)
    {
        return;
    }

    tx_char((char)PROTO_STX);
    tx_char((char)cmd);
    tx_char((char)len);

    // 길이가 0(NULL)이면 DATA 영역 없이 바로 ETX 전송
    if (len > 0 && data != NULL)
    {
        tx_str((const char *)data, (int)len);
    }

    tx_char((char)PROTO_ETX);
}

// 수신 FSM 상태 초기화
void rx_reset_fsm()
{
    g_rx_state = RX_STATE_WAIT_STX;
    g_rx_cmd = 0;
    g_rx_len = 0;
    g_rx_len_val = 0;
    g_rx_len_digits = 0;
    g_rx_idx = 0;
    g_rx_lead_delim = false;
    g_rx_data_overflow = false;
}

// 줄바꿈 문자('\r', '\n') 판별 (프레임 도중 줄이 끊긴 오류 감지용)
bool is_line_break(uint8_t b)
{
    return (b == (uint8_t)'\r' || b == (uint8_t)'\n');
}

// 수신된 ASCII 숫자 문자열("0" ~ "100" 등)을 부호 없는 정수로 변환
bool serial_parse_uint(const uint8_t *buf, uint8_t len, uint16_t *out_val)
{
    if (buf == NULL || len == 0 || out_val == NULL)
    {
        return false;
    }

    uint16_t value = 0;
    for (uint8_t i = 0; i < len; i++)
    {
        if (buf[i] < (uint8_t)'0' || buf[i] > (uint8_t)'9')
        {
            return false;
        }
        value = (uint16_t)(value * 10U + (uint16_t)(buf[i] - (uint8_t)'0'));
    }

    *out_val = value;
    return true;
}

// 실수 온습도 값을 소수 첫째 자리 보존 2바이트 정수(값 * 10)로 변환 (NaN 방어 포함)
int16_t serial_float_to_x10(float val, bool allow_negative)
{
    if (isnan(val))
    {
        return 0;
    }

    if (!allow_negative && val < 0.0f)
    {
        return 0;
    }

    if (val >= 0.0f)
    {
        return (int16_t)(val * 10.0f + 0.5f);
    }

    return (int16_t)(val * 10.0f - 0.5f);
}

// 조도 ADC 값을 2바이트 부호 없는 정수(0 ~ 1023)로 보정
uint16_t serial_clamp_cds(int cds_val)
{
    if (cds_val < 0)
    {
        return 0U;
    }
    if (cds_val > 1023)
    {
        return 1023U;
    }
    return (uint16_t)cds_val;
}

// 거리(cm)를 2바이트 부호 없는 정수로 변환 (타임아웃/미측정 음수·NaN은 0cm 처리)
uint16_t serial_clamp_dist_cm(float dist_f)
{
    if (isnan(dist_f) || dist_f < 0.0f)
    {
        return 0U;
    }
    return (uint16_t)(dist_f + 0.5f);
}

// 부팅 시 스위치 1~4(INPUT_PULLUP)의 LOW 단락·고착 여부 점검
bool switches_boot_check()
{
    bool sw1_ok = (digitalRead(PIN_SW1) == HIGH);
    bool sw2_ok = (digitalRead(PIN_SW2) == HIGH);
    bool sw3_ok = (digitalRead(PIN_SW3) == HIGH);
    bool sw4_ok = (digitalRead(PIN_SW4) == HIGH);

    return sw1_ok && sw2_ok && sw3_ok && sw4_ok;
}

// 부팅 시 전체 모듈(DHT22, HC-SR04, CDS, 스위치 1~4) 이상 여부 일괄 점검
bool serial_boot_check()
{
    bool dist_ok = distance_boot_check();
    bool cds_ok = brightness_boot_check();
    bool sw_ok = switches_boot_check();

    return dist_ok && cds_ok && sw_ok;
}

// 부팅 점검 결과 출력 (모두 정상 -> System ON, 하나라도 이상 -> System Error)
void serial_send_boot()
{
    if (serial_boot_check())
    {
        Printf("System ON\n");
    }
    else
    {
        Printf("System Error\n");
    }
}

// 현재 볼륨 입력 모드 문자열 출력
void serial_print_input_mode()
{
    if (g_serial_input_mode == VOLUME_MODE_SERIAL)
    {
        Printf("input mode : Serial\n");
    }
    else
    {
        Printf("input mode : ADC\n");
    }
}

// '1' 명령: 볼륨(1바이트) 패킹 후 텍스트 출력
void print_volume()
{
    uint8_t payload[1];
    payload[0] = sound_get_volume();

    Printf("volume : %u%%\n", (unsigned int)payload[0]);
}

// '2' 명령: 온도(2바이트, 온도*10) 패킹 후 텍스트 출력
void print_temp()
{
    uint8_t payload[2];
    int16_t temp_x10 = serial_float_to_x10(distance_get_temp(), true);

    payload[0] = (uint8_t)(((uint16_t)temp_x10) >> 8);
    payload[1] = (uint8_t)(((uint16_t)temp_x10) & 0xFFU);

    int16_t out_temp_x10 = (int16_t)(((uint16_t)payload[0] << 8) | (uint16_t)payload[1]);
    int temp_abs = (out_temp_x10 < 0) ? (int)(-out_temp_x10) : (int)out_temp_x10;

    if (out_temp_x10 < 0)
    {
        Printf("Temperature : -%d.%d C\n", temp_abs / 10, temp_abs % 10);
    }
    else
    {
        Printf("Temperature : %d.%d C\n", temp_abs / 10, temp_abs % 10);
    }
}

// '3' 명령: 습도(2바이트, 습도*10) 패킹 후 텍스트 출력
void print_humi()
{
    uint8_t payload[2];
    int16_t humi_x10 = serial_float_to_x10(distance_get_humi(), false);

    payload[0] = (uint8_t)(((uint16_t)humi_x10) >> 8);
    payload[1] = (uint8_t)(((uint16_t)humi_x10) & 0xFFU);

    int16_t out_humi_x10 = (int16_t)(((uint16_t)payload[0] << 8) | (uint16_t)payload[1]);
    int humi_abs = (out_humi_x10 < 0) ? (int)(-out_humi_x10) : (int)out_humi_x10;

    Printf("Humidity : %d.%d%%\n", humi_abs / 10, humi_abs % 10);
}

// '4' 명령: 초음파 거리(2바이트, cm) 패킹 후 distance : datacm\n 형식 출력
void print_dist()
{
    uint8_t payload[2];
    uint16_t dist_u16 = serial_clamp_dist_cm(distance_get_dist());

    payload[0] = (uint8_t)(dist_u16 >> 8);
    payload[1] = (uint8_t)(dist_u16 & 0xFFU);

    uint16_t out_dist = (uint16_t)(((uint16_t)payload[0] << 8) | (uint16_t)payload[1]);
    Printf("distance : %ucm\n", (unsigned int)out_dist);
}

// '5' 명령: 조도(2바이트, 0 ~ 1023) 패킹 후 텍스트 출력
void print_bringt()
{
    uint8_t payload[2];
    uint16_t cds_u16 = serial_clamp_cds(brightness_get_cds());

    payload[0] = (uint8_t)(cds_u16 >> 8);
    payload[1] = (uint8_t)(cds_u16 & 0xFFU);

    uint16_t out_cds = (uint16_t)(((uint16_t)payload[0] << 8) | (uint16_t)payload[1]);
    Printf("CDS : %u\n", (unsigned int)out_cds);
}

// STATUS 명령 처리: 7바이트 데이터(볼륨 1B, 온도 2B, 습도 2B, 조도 2B) 패킹 후 지정 형식으로 출력
void serial_exec_status()
{
    uint8_t payload[7];

    // 1. 각 모듈에서 최신 볼륨 및 센서 값 수집 후 지정 바이트 크기로 변환
    uint8_t vol = sound_get_volume();
    int16_t temp_x10 = serial_float_to_x10(distance_get_temp(), true);
    int16_t humi_x10 = serial_float_to_x10(distance_get_humi(), false);
    uint16_t cds_u16 = serial_clamp_cds(brightness_get_cds());

    // 2. 프로토콜 DATA 7바이트 패킹 (Big-Endian)
    //    [0]: 볼륨(1B) / [1..2]: 온도*10(2B) / [3..4]: 습도*10(2B) / [5..6]: 조도(2B)
    payload[0] = vol;
    payload[1] = (uint8_t)(((uint16_t)temp_x10) >> 8);
    payload[2] = (uint8_t)(((uint16_t)temp_x10) & 0xFFU);
    payload[3] = (uint8_t)(((uint16_t)humi_x10) >> 8);
    payload[4] = (uint8_t)(((uint16_t)humi_x10) & 0xFFU);
    payload[5] = (uint8_t)(cds_u16 >> 8);
    payload[6] = (uint8_t)(cds_u16 & 0xFFU);

    // 3. 7바이트 데이터에서 각 항목을 복원하여 지정 형식으로 출력
    uint8_t out_vol = payload[0];
    int16_t out_temp_x10 = (int16_t)(((uint16_t)payload[1] << 8) | (uint16_t)payload[2]);
    int16_t out_humi_x10 = (int16_t)(((uint16_t)payload[3] << 8) | (uint16_t)payload[4]);
    uint16_t out_cds = (uint16_t)(((uint16_t)payload[5] << 8) | (uint16_t)payload[6]);

    int temp_abs = (out_temp_x10 < 0) ? (int)(-out_temp_x10) : (int)out_temp_x10;
    int humi_abs = (out_humi_x10 < 0) ? (int)(-out_humi_x10) : (int)out_humi_x10;

    Printf("volume : %u%%\n", (unsigned int)out_vol);
    Printf("Humidity : %d.%d%%\n", humi_abs / 10, humi_abs % 10);
    if (out_temp_x10 < 0)
    {
        Printf("Temperature : -%d.%d C\n", temp_abs / 10, temp_abs % 10);
    }
    else
    {
        Printf("Temperature : %d.%d C\n", temp_abs / 10, temp_abs % 10);
    }
    Printf("CDS : %u\n", (unsigned int)out_cds);
}

// 수신 완료된 1바이트 명령 실행
void serial_run_command()
{
    if (g_rx_cmd == CMD_BOOT)
    {
        if (g_rx_len != 0)
        {
            Printf("RX error\n");
            return;
        }
        serial_send_boot();
    }
    else if (g_rx_cmd == CMD_STATUS)
    {
        if (g_rx_len != 0)
        {
            Printf("RX error\n");
            return;
        }
        serial_exec_status();
    }
    else if (g_rx_cmd == CMD_VOL || g_rx_cmd == (uint8_t)'v')
    {
        // 볼륨 설정 데이터는 문자열 "0" ~ "100" (1 ~ 3바이트)만 허용
        if (g_rx_len < 1 || g_rx_len > 3)
        {
            Printf("RX error\n");
            return;
        }

        uint16_t parsed_vol = 0;
        if (!serial_parse_uint(g_rx_data, g_rx_len, &parsed_vol))
        {
            Printf("RX error\n");
            return;
        }

        if (parsed_vol > 100U)
        {
            Printf("Invalid Volume (0~100)\n");
            return;
        }

        if (g_serial_input_mode != VOLUME_MODE_SERIAL)
        {
            Printf("input mode : ADC (SW4 required)\n");
            return;
        }

        uint8_t vol_val = (uint8_t)parsed_vol;
        sound_set_serial_volume(vol_val);
        Printf("volume : %u%%\n", (unsigned int)vol_val);
    }
    else if (g_rx_cmd == CMD_PRINT_VOL)
    {
        if (g_rx_len != 0)
        {
            Printf("RX error\n");
            return;
        }
        print_volume();
    }
    else if (g_rx_cmd == CMD_PRINT_TEMP)
    {
        if (g_rx_len != 0)
        {
            Printf("RX error\n");
            return;
        }
        print_temp();
    }
    else if (g_rx_cmd == CMD_PRINT_HUMI)
    {
        if (g_rx_len != 0)
        {
            Printf("RX error\n");
            return;
        }
        print_humi();
    }
    else if (g_rx_cmd == CMD_PRINT_DIST)
    {
        if (g_rx_len != 0)
        {
            Printf("RX error\n");
            return;
        }
        print_dist();
    }
    else if (g_rx_cmd == CMD_PRINT_BRINGT)
    {
        if (g_rx_len != 0)
        {
            Printf("RX error\n");
            return;
        }
        print_bringt();
    }
    else
    {
        Printf("Invalid Command : 0x%02X\n", (unsigned int)g_rx_cmd);
    }
}

// 시리얼 수신 바이트를 상태 기계(FSM)로 디코딩
// 지원 형식: <1>, <|1|>, <1|0|0>, <|1|0|0|>, <V|2|50>, <|V|2|50|>
void rx_decode()
{
    // 패킷 하나가 완성되면 실행을 위해 멈추고, 남은 바이트는 다음 loop에서 이어 읽음
    while (Serial.available() > 0 && !g_rx_ready)
    {
        uint8_t b = (uint8_t)rx_char();

        if (g_rx_state == RX_STATE_WAIT_STX)
        {
            // STX('<')가 들어와야만 패킷 수신 시작
            if (b == PROTO_STX)
            {
                rx_reset_fsm();
                g_rx_state = RX_STATE_CMD;
            }
        }
        else if (g_rx_state == RX_STATE_CMD)
        {
            if (b == (uint8_t)' ')
            {
                continue;
            }
            if (is_line_break(b))
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
            else if (b == PROTO_STX)
            {
                Printf("RX error\n");
                rx_reset_fsm();
                g_rx_state = RX_STATE_CMD;
            }
            else if (b == PROTO_DELIM)
            {
                // '<' 직후 선행 '|'는 1회만 허용 (연속 '||'는 에러)
                if (!g_rx_lead_delim)
                {
                    g_rx_lead_delim = true;
                }
                else
                {
                    Printf("RX error\n");
                    rx_reset_fsm();
                }
            }
            else if (b == PROTO_ETX)
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
            else
            {
                // 명령어 1바이트 저장 후 구분자/ETX 판별 단계로 이동
                g_rx_cmd = b;
                g_rx_state = RX_STATE_AFTER_CMD;
            }
        }
        else if (g_rx_state == RX_STATE_AFTER_CMD)
        {
            if (b == (uint8_t)' ')
            {
                continue;
            }
            if (is_line_break(b))
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
            else if (b == PROTO_STX)
            {
                Printf("RX error\n");
                rx_reset_fsm();
                g_rx_state = RX_STATE_CMD;
            }
            else if (b == PROTO_ETX)
            {
                // <1>처럼 명령어 직후 '>'로 닫힌 경우 길이 0 명령으로 즉시 완성
                g_rx_len = 0;
                g_rx_idx = 0;
                g_rx_ready = true;
                g_rx_state = RX_STATE_WAIT_STX;
            }
            else if (b == PROTO_DELIM)
            {
                // 구분자('|') 이후 문자열 길이("0" ~ "16") 수신 시작
                g_rx_len_val = 0;
                g_rx_len_digits = 0;
                g_rx_state = RX_STATE_LEN;
            }
            else
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
        }
        else if (g_rx_state == RX_STATE_LEN)
        {
            if (b == (uint8_t)' ')
            {
                continue;
            }
            if (is_line_break(b))
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
            else if (b == PROTO_STX)
            {
                Printf("RX error\n");
                rx_reset_fsm();
                g_rx_state = RX_STATE_CMD;
            }
            else if (b >= (uint8_t)'0' && b <= (uint8_t)'9')
            {
                // 문자열로 들어오는 LENGTH("0" ~ "16")를 10진수 정수로 변환
                g_rx_len_val = (uint16_t)(g_rx_len_val * 10U + (uint16_t)(b - (uint8_t)'0'));
                g_rx_len_digits++;

                if (g_rx_len_digits > 2 || g_rx_len_val > PROTO_MAX_LEN)
                {
                    Printf("RX error\n");
                    rx_reset_fsm();
                }
            }
            else if (b == PROTO_DELIM)
            {
                if (g_rx_len_digits == 0)
                {
                    Printf("RX error\n");
                    rx_reset_fsm();
                }
                else
                {
                    g_rx_len = (uint8_t)g_rx_len_val;
                    g_rx_idx = 0;
                    g_rx_data_overflow = false;

                    if (g_rx_len == 0)
                    {
                        g_rx_state = RX_STATE_NULL_DATA;
                    }
                    else
                    {
                        g_rx_state = RX_STATE_DATA;
                    }
                }
            }
            else if (b == PROTO_ETX)
            {
                // <|1|> 또는 <1|0> 형식만 길이 0으로 허용, 데이터 누락(<V|2>)은 에러
                if ((g_rx_len_digits == 0 && g_rx_lead_delim) || (g_rx_len_digits > 0 && g_rx_len_val == 0))
                {
                    g_rx_len = 0;
                    g_rx_idx = 0;
                    g_rx_ready = true;
                    g_rx_state = RX_STATE_WAIT_STX;
                }
                else
                {
                    Printf("RX error\n");
                    rx_reset_fsm();
                }
            }
            else
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
        }
        else if (g_rx_state == RX_STATE_NULL_DATA)
        {
            if (b == (uint8_t)' ')
            {
                continue;
            }
            if (is_line_break(b))
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
            else if (b == PROTO_STX)
            {
                Printf("RX error\n");
                rx_reset_fsm();
                g_rx_state = RX_STATE_CMD;
            }
            else if (b == PROTO_ETX)
            {
                // <1|0|> 형식 허용
                g_rx_ready = true;
                g_rx_state = RX_STATE_WAIT_STX;
            }
            else if (b == PROTO_DELIM)
            {
                // <|1|0||> 형식의 후행 '|' 처리
                g_rx_state = RX_STATE_ETX;
            }
            else if (b == (uint8_t)'0' || b == 0U)
            {
                // <1|0|0>, <|1|0|0|>의 NULL 표기('0') 수신 후 종료 대기
                g_rx_state = RX_STATE_AFTER_NULL;
            }
            else
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
        }
        else if (g_rx_state == RX_STATE_AFTER_NULL)
        {
            if (b == (uint8_t)' ')
            {
                continue;
            }
            if (is_line_break(b))
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
            else if (b == PROTO_STX)
            {
                Printf("RX error\n");
                rx_reset_fsm();
                g_rx_state = RX_STATE_CMD;
            }
            else if (b == PROTO_DELIM)
            {
                // <|1|0|0|>의 후행 '|' 통과 후 '>' 검증으로 이동
                g_rx_state = RX_STATE_ETX;
            }
            else if (b == PROTO_ETX)
            {
                // <1|0|0> 완성
                g_rx_ready = true;
                g_rx_state = RX_STATE_WAIT_STX;
            }
            else
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
        }
        else if (g_rx_state == RX_STATE_DATA)
        {
            if (is_line_break(b))
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
            else if (b == PROTO_STX)
            {
                Printf("RX error\n");
                rx_reset_fsm();
                g_rx_state = RX_STATE_CMD;
            }
            else if (b == PROTO_DELIM)
            {
                // 후행 '|' 도착 시 실제 입력 바이트 수가 지정 길이와 정확히 일치해야 통과
                if (!g_rx_data_overflow && g_rx_idx == g_rx_len)
                {
                    g_rx_state = RX_STATE_ETX;
                }
                else
                {
                    Printf("RX error\n");
                    rx_reset_fsm();
                }
            }
            else if (b == PROTO_ETX)
            {
                // ETX('>') 도착 시 실제 입력 바이트 수가 지정 길이와 정확히 일치해야 통과
                if (!g_rx_data_overflow && g_rx_idx == g_rx_len)
                {
                    g_rx_ready = true;
                    g_rx_state = RX_STATE_WAIT_STX;
                }
                else
                {
                    Printf("RX error\n");
                    rx_reset_fsm();
                }
            }
            else
            {
                // 지정 길이 이내면 DATA 저장, 지정 길이를 넘기면 초과 플래그 설정
                if (g_rx_idx < g_rx_len && g_rx_idx < PROTO_MAX_LEN)
                {
                    g_rx_data[g_rx_idx] = b;
                    g_rx_idx++;
                }
                else
                {
                    g_rx_data_overflow = true;
                }
            }
        }
        else
        {
            // RX_STATE_ETX: 후행 '|' 직후 '>' 검증
            if (b == (uint8_t)' ')
            {
                continue;
            }
            if (is_line_break(b))
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
            else if (b == PROTO_STX)
            {
                Printf("RX error\n");
                rx_reset_fsm();
                g_rx_state = RX_STATE_CMD;
            }
            else if (b == PROTO_ETX)
            {
                g_rx_ready = true;
                g_rx_state = RX_STATE_WAIT_STX;
            }
            else
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
        }
    }
}

// setup()에서 다른 센서·사운드 모듈 초기화 완료 후, interrupt_init() 직전에 호출
void serial_init()
{
    // 스위치 4(D10 = PB2 = PCINT2) 내부 풀업 초기화
    pinMode(PIN_SW4, INPUT_PULLUP);

    // 기본 볼륨 입력 모드를 가변저항(ADC)으로 설정
    g_serial_input_mode = VOLUME_MODE_ADC;
    sound_set_input_mode(g_serial_input_mode);

    rx_reset_fsm();
    g_rx_ready = false;

    // 9600 bps 시리얼 시작 (교안과 동일하게 모니터 연결 대기 100ms 부여)
    Serial.begin(9600);
    delay(100);

    // 1. 부팅 점검 실행 및 결과 출력 (System ON / System Error)
    serial_send_boot();

    // 2. 부팅 직후 STATUS 명령 실행 (7바이트 데이터 패킹 및 지정 형식 출력)
    serial_exec_status();

    // 3. 초기 볼륨 입력 모드 출력 (input mode : ADC)
    serial_print_input_mode();
}

// loop()에서 계속 호출하는 시리얼 및 스위치 4 모드 전환 갱신 함수
void serial_update()
{
    // 1. 스위치 4 인터럽트(PCINT2) 요청 확인 후 볼륨 입력 모드 전환
    bool toggle_req = false;
    noInterrupts();
    toggle_req = g_sw4_toggle_req;
    g_sw4_toggle_req = false;
    interrupts();

    if (toggle_req)
    {
        if (g_serial_input_mode == VOLUME_MODE_ADC)
        {
            g_serial_input_mode = VOLUME_MODE_SERIAL;
        }
        else
        {
            g_serial_input_mode = VOLUME_MODE_ADC;
        }

        sound_set_input_mode(g_serial_input_mode);
        serial_print_input_mode();
    }

    // 2. 시리얼 수신 데이터 FSM 디코딩 및 완성 명령 실행
    rx_decode();

    if (g_rx_ready)
    {
        serial_run_command();
        g_rx_ready = false;
        rx_reset_fsm();
    }
}