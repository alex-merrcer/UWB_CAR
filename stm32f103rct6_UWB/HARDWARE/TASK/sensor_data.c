#include "sensor_data.h"
#include "gy95.h"
#include "adc.h"
#include "delay.h"

/* Global sensor data */
SensorData_t g_sensor_data;

static uint32_t last_sensor_time = 0;
#define SENSOR_INTERVAL_MS  10  /* 100Hz sensor sampling */

void sensor_data_init(void)
{
    g_sensor_data.gas_adc_value = 0;
    g_sensor_data.gas_concentration = 0.0f;

    g_sensor_data.yaw = 0.0f;
    g_sensor_data.pitch = 0.0f;
    g_sensor_data.roll = 0.0f;

    g_sensor_data.uwb_x = 0.0f;
    g_sensor_data.uwb_y = 0.0f;
    g_sensor_data.uwb_z = 0.0f;
    g_sensor_data.uwb_valid = 0;

    g_sensor_data.sensor_ready = 0;
    g_sensor_data.timestamp = 0;
}

void sensor_data_update(void)
{
    static uint32_t tick_count = 0;
    tick_count++;
    g_sensor_data.timestamp = tick_count;
}

/* Called from main loop — reads gyroscope and ADC */
void sensor_process(void)
{
    uint32_t now = millis();
    if (now - last_sensor_time < SENSOR_INTERVAL_MS)
        return;
    last_sensor_time = now;

    /* Read gyroscope yaw */
    g_sensor_data.yaw = GY95_now();

    /* Read gas sensor ADC */
    g_sensor_data.gas_adc_value = Get_Adc_Average(1, 10);

    sensor_data_update();
}
