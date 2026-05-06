#include "gy95.h"

#include "delay.h"

#define GY95_I2C_DELAY_US           4U
#define GY95_SLAVE_ADDR             0xA4U
#define GY95_SAMPLE_RATE_REG        0x02U
#define GY95_YAW_REG                0x18U
#define GY95_POLL_PERIOD_MS         20U

static Gy95Data_t g_gy95_data;
static uint8_t g_baseline_ready = 0U;
static float g_baseline_yaw_deg = 0.0f;
static uint32_t g_last_poll_ms = 0U;

static void gy95_delay(void)
{
    delay_us(GY95_I2C_DELAY_US);
}

static float gy95_normalize_deg_180(float angle_deg)
{
    while (angle_deg > 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static float gy95_normalize_deg_360(float angle_deg)
{
    while (angle_deg >= 360.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg < 0.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static u8 gy95_i2c_start(void)
{
    SDA_H();
    SCL_H();
    gy95_delay();

    if (!SDA_READ())
    {
        return 0U;
    }

    SDA_L();
    gy95_delay();
    SCL_L();
    gy95_delay();

    return 1U;
}

static void gy95_i2c_stop(void)
{
    SDA_L();
    gy95_delay();
    SCL_H();
    gy95_delay();
    SDA_H();
    gy95_delay();
}

static void gy95_i2c_send_ack(u8 nack)
{
    if (nack)
    {
        SDA_H();
    }
    else
    {
        SDA_L();
    }

    gy95_delay();
    SCL_H();
    gy95_delay();
    SCL_L();
    gy95_delay();
}

static u8 gy95_i2c_wait_ack(void)
{
    uint16_t timeout = 0U;

    SDA_H();
    gy95_delay();
    SCL_H();
    gy95_delay();

    while (SDA_READ())
    {
        timeout++;
        if (timeout > 400U)
        {
            SCL_L();
            return 0U;
        }
    }

    SCL_L();
    gy95_delay();
    return 1U;
}

static void gy95_i2c_send_byte(u8 data)
{
    u8 bit_index;

    for (bit_index = 0U; bit_index < 8U; ++bit_index)
    {
        if ((data & 0x80U) != 0U)
        {
            SDA_H();
        }
        else
        {
            SDA_L();
        }

        gy95_delay();
        SCL_H();
        gy95_delay();
        SCL_L();
        gy95_delay();
        data <<= 1;
    }
}

static u8 gy95_i2c_recv_byte(void)
{
    u8 bit_index;
    u8 data = 0U;

    SDA_H();
    for (bit_index = 0U; bit_index < 8U; ++bit_index)
    {
        data <<= 1;
        SCL_H();
        gy95_delay();
        if (SDA_READ())
        {
            data |= 0x01U;
        }
        SCL_L();
        gy95_delay();
    }

    return data;
}

static uint8_t gy95_read_raw_yaw(float *yaw_deg)
{
    u8 raw_bytes[2];
    int16_t raw_value;

    if ((yaw_deg == 0) || !Single_ReadI2C(GY95_SLAVE_ADDR, GY95_YAW_REG, raw_bytes, 2U))
    {
        return 0U;
    }

    raw_value = (int16_t)(((uint16_t)raw_bytes[1] << 8) | raw_bytes[0]);
    *yaw_deg = gy95_normalize_deg_360(((float)raw_value) / 100.0f);

    return 1U;
}

void GY95_input_Int(void)
{
    GPIO_InitTypeDef gpio_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    gpio_init_structure.GPIO_Pin = GY95_INT_GPIO_PIN;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IPU;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GY95_GPIO_PORT, &gpio_init_structure);
}

void I2C_GY95_GPIO_Config(void)
{
    GPIO_InitTypeDef gpio_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    gpio_init_structure.GPIO_Pin = GY95_SCL_GPIO_PIN | GY95_SDA_GPIO_PIN;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_10MHz;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_Init(GY95_GPIO_PORT, &gpio_init_structure);

    GPIO_SetBits(GY95_GPIO_PORT, GY95_SCL_GPIO_PIN | GY95_SDA_GPIO_PIN);
}

u8 Single_WriteI2C_byte(u8 slave_address, u8 reg_address, u8 data)
{
    if (!gy95_i2c_start())
    {
        gy95_i2c_stop();
        return RESET;
    }

    gy95_i2c_send_byte(slave_address);
    if (!gy95_i2c_wait_ack())
    {
        gy95_i2c_stop();
        return RESET;
    }

    gy95_i2c_send_byte(reg_address);
    if (!gy95_i2c_wait_ack())
    {
        gy95_i2c_stop();
        return RESET;
    }

    gy95_i2c_send_byte(data);
    if (!gy95_i2c_wait_ack())
    {
        gy95_i2c_stop();
        return RESET;
    }

    gy95_i2c_stop();
    return SET;
}

u8 Single_ReadI2C(u8 slave_address, u8 reg_address, u8 *reg_data, u8 length)
{
    if ((reg_data == 0) || (length == 0U))
    {
        return RESET;
    }

    if (!gy95_i2c_start())
    {
        gy95_i2c_stop();
        return RESET;
    }

    gy95_i2c_send_byte(slave_address);
    if (!gy95_i2c_wait_ack())
    {
        gy95_i2c_stop();
        return RESET;
    }

    gy95_i2c_send_byte(reg_address);
    if (!gy95_i2c_wait_ack())
    {
        gy95_i2c_stop();
        return RESET;
    }

    if (!gy95_i2c_start())
    {
        gy95_i2c_stop();
        return RESET;
    }

    gy95_i2c_send_byte((u8)(slave_address | 0x01U));
    if (!gy95_i2c_wait_ack())
    {
        gy95_i2c_stop();
        return RESET;
    }

    while (length > 1U)
    {
        *reg_data++ = gy95_i2c_recv_byte();
        gy95_i2c_send_ack(0U);
        length--;
    }

    *reg_data = gy95_i2c_recv_byte();
    gy95_i2c_send_ack(1U);
    gy95_i2c_stop();

    return SET;
}

void Gy_Init(void)
{
    g_gy95_data.raw_yaw_deg = 0.0f;
    g_gy95_data.relative_yaw_deg = 0.0f;
    g_gy95_data.ready = 0U;
    g_gy95_data.fault = 0U;
    g_gy95_data.update_time_ms = 0U;
    g_baseline_ready = 0U;
    g_baseline_yaw_deg = 0.0f;
    g_last_poll_ms = 0U;

    delay_ms(150);
    Single_WriteI2C_byte(GY95_SLAVE_ADDR, GY95_SAMPLE_RATE_REG, 2U);
    delay_ms(20);
    GY95_start();
}

void gy95_zero_reference(void)
{
    if (g_gy95_data.ready && !g_gy95_data.fault)
    {
        g_baseline_yaw_deg = g_gy95_data.raw_yaw_deg;
        g_gy95_data.relative_yaw_deg = 0.0f;
        Param.Yaw = 0.0f;
    }
}

float GY95_start(void)
{
    float raw_yaw_deg = 0.0f;

    if (gy95_read_raw_yaw(&raw_yaw_deg))
    {
        g_baseline_yaw_deg = raw_yaw_deg;
        g_baseline_ready = 1U;
        g_gy95_data.raw_yaw_deg = raw_yaw_deg;
        g_gy95_data.relative_yaw_deg = 0.0f;
        g_gy95_data.ready = 1U;
        g_gy95_data.fault = 0U;
        g_gy95_data.update_time_ms = millis();
        Param.Yaw = 0.0f;
        My_GY95.yaw = (int16_t)(raw_yaw_deg * 100.0f);
    }

    return g_baseline_yaw_deg;
}

void gy95_poll(uint32_t now_ms)
{
    float raw_yaw_deg = 0.0f;

    if ((g_last_poll_ms != 0U) && ((now_ms - g_last_poll_ms) < GY95_POLL_PERIOD_MS))
    {
        return;
    }

    g_last_poll_ms = now_ms;

    if (!gy95_read_raw_yaw(&raw_yaw_deg))
    {
        g_gy95_data.fault = 1U;
        return;
    }

    if (!g_baseline_ready)
    {
        g_baseline_yaw_deg = raw_yaw_deg;
        g_baseline_ready = 1U;
    }

    g_gy95_data.raw_yaw_deg = raw_yaw_deg;
    g_gy95_data.relative_yaw_deg = gy95_normalize_deg_180(raw_yaw_deg - g_baseline_yaw_deg);
    g_gy95_data.ready = 1U;
    g_gy95_data.fault = 0U;
    g_gy95_data.update_time_ms = now_ms;

    Param.Yaw = g_gy95_data.relative_yaw_deg;
    My_GY95.yaw = (int16_t)(raw_yaw_deg * 100.0f);
}

uint8_t gy95_get_data(Gy95Data_t *data)
{
    if (data == 0)
    {
        return 0U;
    }

    *data = g_gy95_data;
    return (g_gy95_data.ready && !g_gy95_data.fault) ? 1U : 0U;
}

float GY95_now(void)
{
    gy95_poll(millis());
    return gy95_normalize_deg_360(g_gy95_data.relative_yaw_deg);
}

float GY95_now_180(void)
{
    gy95_poll(millis());
    return gy95_normalize_deg_180(g_gy95_data.relative_yaw_deg);
}
