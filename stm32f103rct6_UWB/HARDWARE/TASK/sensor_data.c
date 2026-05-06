#include "sensor_data.h"

#include "adc.h"
#include "gy95.h"

#define SENSOR_ADC_PERIOD_MS     50U

static SensorData_t g_sensor_data;
static uint32_t g_last_adc_ms = 0U;

void sensor_data_init(void)
{
    g_sensor_data.gas_adc_value = 0U;
    g_sensor_data.yaw_deg = 0.0f;
    g_sensor_data.raw_yaw_deg = 0.0f;
    g_sensor_data.yaw_valid = 0U;
    g_sensor_data.update_time_ms = 0U;
    g_last_adc_ms = 0U;
}

void sensor_process(uint32_t now_ms)
{
    Gy95Data_t gy95_data;

    gy95_poll(now_ms);
    if (gy95_get_data(&gy95_data))
    {
        g_sensor_data.yaw_deg = gy95_data.relative_yaw_deg;
        g_sensor_data.raw_yaw_deg = gy95_data.raw_yaw_deg;
        g_sensor_data.yaw_valid = gy95_data.ready && !gy95_data.fault;
        g_sensor_data.update_time_ms = now_ms;
    }
    else
    {
        g_sensor_data.yaw_valid = 0U;
    }

    if ((g_last_adc_ms == 0U) || ((now_ms - g_last_adc_ms) >= SENSOR_ADC_PERIOD_MS))
    {
        g_sensor_data.gas_adc_value = Get_Adc_Average(1, 8);
        g_last_adc_ms = now_ms;
    }
}

const SensorData_t *sensor_data_get(void)
{
    return &g_sensor_data;
}
