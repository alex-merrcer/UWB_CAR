#ifndef __SENSOR_DATA_H
#define __SENSOR_DATA_H

#include "sys.h"

typedef struct
{
    uint16_t gas_adc_value;
    float yaw_deg;
    float raw_yaw_deg;
    uint8_t yaw_valid;
    uint32_t update_time_ms;
} SensorData_t;

void sensor_data_init(void);
void sensor_process(uint32_t now_ms);
const SensorData_t *sensor_data_get(void);

#endif
