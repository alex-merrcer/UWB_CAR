#ifndef __SENSOR_DATA_H
#define __SENSOR_DATA_H

#include "sys.h"

typedef struct {
    /* Gas sensor data */
    uint16_t gas_adc_value;
    float gas_concentration;

    /* Gyroscope data */
    float yaw;
    float pitch;
    float roll;

    /* UWB position data */
    float uwb_x;
    float uwb_y;
    float uwb_z;
    uint8_t uwb_valid;

    /* System state */
    uint8_t sensor_ready;
    uint32_t timestamp;
} SensorData_t;

extern SensorData_t g_sensor_data;

void sensor_data_init(void);
void sensor_data_update(void);
void sensor_process(void);

#endif
