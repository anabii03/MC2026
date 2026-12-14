#include "../header/interrupt.h"

const int RX_STATE_WAIT_STX = 0;
const int RX_STATE_CMD = 1;
const int RX_STATE_LEN = 2;
const int RX_STATE_DATA = 3;
const int RX_STATE_ETX = 4;

int g_rx_state = RX_STATE_WAIT_STX;
uint8_t g_rx_cmd = 0;
uint8_t g_rx_len = 0;
uint8_t g_rx_idx = 0;
uint8_t g_rx_data[PROTO_MAX_LEN];
bool g_rx_ready = false;

int g_serial_input_mode = VOLUME_MODE_ADC;

void tx_char(char txChar)
{
    Serial.write((uint8_t)txChar);
}

void tx_str(const char *txStr, int len)
{
    for (int i = 0; i < len; i++)
    {
        tx_char(txStr[i]);
    }
}

void Printf(const char *fmt, ...)
{
    char text[96];
    va_list args;

    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);

    tx_str(text, (int)strlen(text));
}

char rx_char()
{
    return (char)Serial.read();
}

void serial_send_packet(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    if (len > PROTO_MAX_LEN)
    {
        return;
    }

    tx_char((char)PROTO_STX);
    tx_char((char)cmd);
    tx_char((char)len);

    if (len > 0 && data != NULL)
    {
        tx_str((const char *)data, (int)len);
    }

    tx_char((char)PROTO_ETX);
}

void rx_reset_fsm()
{
    g_rx_state = RX_STATE_WAIT_STX;
    g_rx_cmd = 0;
    g_rx_len = 0;
    g_rx_idx = 0;
}

bool parse_length_byte(uint8_t b, uint8_t *out_len)
{
    if (b <= PROTO_MAX_LEN)
    {
        *out_len = b;
        return true;
    }
    if (b >= (uint8_t)'0' && b <= (uint8_t)'9')
    {
        *out_len = (uint8_t)(b - (uint8_t)'0');
        return true;
    }
    if (b >= (uint8_t)'A' && b <= (uint8_t)'G')
    {
        *out_len = (uint8_t)(10U + (b - (uint8_t)'A'));
        return true;
    }
    if (b >= (uint8_t)'a' && b <= (uint8_t)'g')
    {
        *out_len = (uint8_t)(10U + (b - (uint8_t)'a'));
        return true;
    }
    return false;
}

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

uint16_t serial_clamp_dist_cm(float dist_f)
{
    if (isnan(dist_f) || dist_f < 0.0f)
    {
        return 0U;
    }
    return (uint16_t)(dist_f + 0.5f);
}

bool switches_boot_check()
{
    bool sw1_ok = (digitalRead(PIN_SW1) == HIGH);
    bool sw2_ok = (digitalRead(PIN_SW2) == HIGH);
    bool sw3_ok = (digitalRead(PIN_SW3) == HIGH);
    bool sw4_ok = (digitalRead(PIN_SW4) == HIGH);

    return sw1_ok && sw2_ok && sw3_ok && sw4_ok;
}

bool serial_boot_check()
{
    bool dist_ok = distance_boot_check();
    bool cds_ok = brightness_boot_check();
    bool sw_ok = switches_boot_check();

    return dist_ok && cds_ok && sw_ok;
}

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

void print_volume()
{
    uint8_t payload[1];
    payload[0] = sound_get_volume();

    Printf("volume : %u%%\n", (unsigned int)payload[0]);
}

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

void print_dist()
{
    uint8_t payload[2];
    uint16_t dist_u16 = serial_clamp_dist_cm(distance_get_dist());

    payload[0] = (uint8_t)(dist_u16 >> 8);
    payload[1] = (uint8_t)(dist_u16 & 0xFFU);

    uint16_t out_dist = (uint16_t)(((uint16_t)payload[0] << 8) | (uint16_t)payload[1]);
    Printf("distance : %ucm\n", (unsigned int)out_dist);
}

void print_bringt()
{
    uint8_t payload[2];
    uint16_t cds_u16 = serial_clamp_cds(brightness_get_cds());

    payload[0] = (uint8_t)(cds_u16 >> 8);
    payload[1] = (uint8_t)(cds_u16 & 0xFFU);

    uint16_t out_cds = (uint16_t)(((uint16_t)payload[0] << 8) | (uint16_t)payload[1]);
    Printf("CDS : %u\n", (unsigned int)out_cds);
}

void serial_exec_status()
{
    uint8_t payload[7];

    uint8_t vol = sound_get_volume();
    int16_t temp_x10 = serial_float_to_x10(distance_get_temp(), true);
    int16_t humi_x10 = serial_float_to_x10(distance_get_humi(), false);
    uint16_t cds_u16 = serial_clamp_cds(brightness_get_cds());

    payload[0] = vol;
    payload[1] = (uint8_t)(((uint16_t)temp_x10) >> 8);
    payload[2] = (uint8_t)(((uint16_t)temp_x10) & 0xFFU);
    payload[3] = (uint8_t)(((uint16_t)humi_x10) >> 8);
    payload[4] = (uint8_t)(((uint16_t)humi_x10) & 0xFFU);
    payload[5] = (uint8_t)(cds_u16 >> 8);
    payload[6] = (uint8_t)(cds_u16 & 0xFFU);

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
    else if (g_rx_cmd == CMD_VOL)
    {
        if (g_rx_len != 1)
        {
            Printf("RX error\n");
            return;
        }

        uint8_t vol_val = g_rx_data[0];
        if (vol_val > 100U)
        {
            Printf("Invalid Volume (0~100)\n");
            return;
        }

        if (g_serial_input_mode != VOLUME_MODE_SERIAL)
        {
            Printf("input mode : ADC (SW4 required)\n");
            return;
        }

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

void rx_decode()
{
    while (Serial.available() > 0 && !g_rx_ready)
    {
        uint8_t b = (uint8_t)rx_char();

        if (g_rx_state == RX_STATE_WAIT_STX)
        {
            if (b == PROTO_STX)
            {
                g_rx_cmd = 0;
                g_rx_len = 0;
                g_rx_idx = 0;
                g_rx_state = RX_STATE_CMD;
            }
        }
        else if (g_rx_state == RX_STATE_CMD)
        {
            if (b == PROTO_STX)
            {
                g_rx_cmd = 0;
                g_rx_len = 0;
                g_rx_idx = 0;
            }
            else if (b == PROTO_ETX)
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
            else
            {
                g_rx_cmd = b;
                g_rx_state = RX_STATE_LEN;
            }
        }
        else if (g_rx_state == RX_STATE_LEN)
        {
            if (b == PROTO_ETX)
            {
                g_rx_len = 0;
                g_rx_idx = 0;
                g_rx_ready = true;
                g_rx_state = RX_STATE_WAIT_STX;
            }
            else if (!parse_length_byte(b, &g_rx_len))
            {
                Printf("RX error\n");
                rx_reset_fsm();
            }
            else
            {
                g_rx_idx = 0;
                if (g_rx_len == 0)
                {
                    g_rx_state = RX_STATE_ETX;
                }
                else
                {
                    g_rx_state = RX_STATE_DATA;
                }
            }
        }
        else if (g_rx_state == RX_STATE_DATA)
        {
            g_rx_data[g_rx_idx] = b;
            g_rx_idx++;

            if (g_rx_idx >= g_rx_len)
            {
                g_rx_state = RX_STATE_ETX;
            }
        }
        else
        {
            if (b == PROTO_ETX)
            {
                g_rx_ready = true;
            }
            else
            {
                Printf("RX error\n");
            }
            g_rx_state = RX_STATE_WAIT_STX;
        }
    }
}

void serial_init()
{
    pinMode(PIN_SW4, INPUT_PULLUP);

    g_serial_input_mode = VOLUME_MODE_ADC;
    sound_set_input_mode(g_serial_input_mode);

    rx_reset_fsm();
    g_rx_ready = false;

    Serial.begin(9600);
    delay(100);

    serial_send_boot();
    serial_exec_status();
    serial_print_input_mode();
}

void serial_update()
{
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

    rx_decode();

    if (g_rx_ready)
    {
        serial_run_command();
        g_rx_ready = false;
        rx_reset_fsm();
    }
}