#include "em_hal.h"
#include "em_adc.h"
#include "em_motor.h"
#include "em_ble.h"
#include "utils/em_queue.h"

int freq = 2000;    //设置频率2000kHz
int channel = 0;    //通道号，取值0 ~ 15
int resolution = 8; //分辨率，取值0~20，占空比duty最大取值为2^resolution-1

bool need_report = false;


#define EPISON 1e-7

static uint8_t soc_from_voltage(uint32_t mv)
{
    static const uint16_t mv_table[] = {3300, 3550, 3620, 3680, 3730, 3790, 3850, 3920, 4000, 4100, 4200};
    static const uint8_t soc_table[] = {0, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
    const uint8_t n = (uint8_t)(sizeof(mv_table) / sizeof(mv_table[0]));
    if (mv <= mv_table[0])
        return soc_table[0];
    if (mv >= mv_table[n - 1])
        return soc_table[n - 1];
    for (uint8_t i = 1; i < n; i++)
    {
        if (mv < mv_table[i])
        {
            uint32_t mv0 = mv_table[i - 1];
            uint32_t mv1 = mv_table[i];
            uint32_t soc0 = soc_table[i - 1];
            uint32_t soc1 = soc_table[i];
            uint32_t num = (mv - mv0) * (soc1 - soc0);
            uint32_t den = (mv1 - mv0);
            return (uint8_t)(soc0 + (den ? (num / den) : 0));
        }
    }
    return soc_table[n - 1];
}

static bool battery_update_idle()
{
    device_state_t *d = get_device_state();
    bool printing = (d->printer_state == PRINTER_STATUS_START) || (d->printer_state == PRINTER_STATUS_WORKING);
    bool ble_busy = (get_ble_rx_leftline() > 0);
    if (get_ble_connect())
    {
        uint32_t now = millis();
        uint32_t last = get_ble_last_write_ms();
        ble_busy = ble_busy || (now >= last && (now - last) < 300);
    }
    return !printing && !motor_is_running() && !ble_busy;
}

void read_battery()
{
    static bool initialized = false;
    static float load_mv = 0.0f;
    static float ocv_mv = 0.0f;
    static uint8_t soc = 100;

    uint32_t adc_mv = (uint32_t)get_adc_volts();
    uint32_t battery_mv = adc_mv * 2;
    if (!initialized)
    {
        load_mv = (float)battery_mv;
        ocv_mv = (float)battery_mv;
        soc = soc_from_voltage(battery_mv);
        initialized = true;
    }
    else
    {
        load_mv = load_mv + 0.30f * ((float)battery_mv - load_mv);
    }

    bool idle = battery_update_idle();
    if (idle)
    {
        ocv_mv = ocv_mv + 0.12f * (load_mv - ocv_mv);
        uint8_t target = soc_from_voltage((uint32_t)(ocv_mv + 0.5f));
        if (target > soc)
        {
            uint8_t step = 1;
            soc = (uint8_t)((target - soc <= step) ? target : (soc + step));
        }
        else if (target < soc)
        {
            uint8_t step = 2;
            soc = (uint8_t)((soc - target <= step) ? target : (soc - step));
        }
    }

    get_device_state()->battery = soc;
    Serial.printf("battery = %d\n", get_device_state()->battery);
}

void read_temperature()
{
    float temperatrue = get_adc_temperatrue();
    Serial.printf("temperature = %f\n",temperatrue);
    if(temperatrue >= EPISON){
        get_device_state()->temperature = temperatrue;
    }else{
        get_device_state()->temperature = 0;
    }
}

void run_beep(beep_type_e type){
#ifdef BEEP_MODE
    switch (type)
    {
    case BEEP_CONNECT:
        ledcWriteNote(channel,NOTE_F,5);
        delay(100);
        ledcWrite(channel, 0);
        break;
    case BEEP_WARN:
        ledcWriteNote(channel,NOTE_D,5);
        delay(100);
        ledcWrite(channel, 0);
        delay(100);
        ledcWriteNote(channel,NOTE_D,5);
        delay(100);
        ledcWrite(channel, 0);
        delay(100);
        ledcWriteNote(channel,NOTE_D,5);
        delay(100);
        ledcWrite(channel, 0);
        break;
    case BEEP_PRINTER_START:
        ledcWriteNote(channel,NOTE_D,5);
        delay(100);
        ledcWrite(channel, 0);
        break;
    default:
        break;
    }
#endif
}

void run_led(led_type_e type){
    switch (type)
    {
    case LED_CONNECT:
        digitalWrite(PIN_LED, 0);
        delay(100);
        digitalWrite(PIN_LED, 1);
        break;
    case LED_WARN:
        digitalWrite(PIN_LED, 0);
        delay(100);
        digitalWrite(PIN_LED, 1);
        delay(100);
        digitalWrite(PIN_LED, 0);
        delay(100);
        digitalWrite(PIN_LED, 1);
        delay(100);
        digitalWrite(PIN_LED, 0);
        delay(100);
        digitalWrite(PIN_LED, 1);
        break;
    case LED_PRINTER_START:
        digitalWrite(PIN_LED, 0);
        delay(100);
        digitalWrite(PIN_LED, 1);
        break;
    default:
        break;
    }
}

void ARDUINO_ISR_ATTR paper_isr()
{
    need_report = true;
    set_device_paper_status(PAPER_STATUS_LACK);
    detachInterrupt(PIN_PAPER);
}

void read_paper_statue()
{
    if(digitalRead(PIN_PAPER) == PAPER_STATUS_NORMAL){
        get_device_state()->paper_state = PAPER_STATUS_NORMAL;
        attachInterrupt(PIN_PAPER, paper_isr, RISING);
    }else{
        get_device_state()->paper_state = PAPER_STATUS_LACK;
    }
    Serial.printf("paper_state = %d  %d\n",get_device_state()->paper_state,digitalRead(PIN_PAPER));
}

bool read_paper_irq_need_report_status()
{
    if (need_report)
    {
        need_report = false;
        return true;
    }
    else
        return false;
}

void read_all_hal()
{
    read_battery();
    read_temperature();
    read_paper_statue();
}

void init_hal()
{
    //缺纸IO初始化
    pinMode(PIN_PAPER, INPUT);
    attachInterrupt(PIN_PAPER, paper_isr, RISING);

#ifdef BEEP_MODE
    //蜂鸣器初始化  
    //设置通道频率和分辨率
    ledcSetup(channel, freq, resolution);
    //将通道0与引脚15连接
    ledcAttachPin(PIN_BEEP, channel);   
#endif

    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, 1);
}
