/*
 * ============================================================================
 * 文件名：gy95.c
 * ============================================================================
 * 【文件功能】GY95 姿态传感器（IMU）驱动实现
 * 【在系统中的角色】
 *   通过软件 I2C 与 GY95 通信，核心目标是稳定获得偏航角（yaw）。
 *   调用链：sensor_data.c → gy95_poll() → I2C 读取 → 更新全局姿态
 * 【核心原理】
 *   GY95 是一款九轴姿态传感器，内部集成陀螺仪+加速度计+磁力计，
 *   通过 DMP 算法输出欧拉角。本项目只使用偏航角（yaw）。
 *   输出格式：16 位有符号整数，单位 0.01°，范围 0~36000（对应 0~360°）
 * 【关键常量】
 *   GY95_SLAVE_ADDR = 0xA4  — I2C 从机地址
 *   GY95_YAW_REG = 0x18     — 偏航角寄存器地址
 *   GY95_POLL_PERIOD_MS = 20 — 轮询周期 20ms（50Hz）
 * ============================================================================
 */
#include "gy95.h"
#include "delay.h"

/* ===== GY95 I2C 通信常量 ===== */
#define GY95_I2C_DELAY_US    4U       /* 软件 I2C 时序延迟（微秒） */
#define GY95_SLAVE_ADDR      0xA4U    /* GY95 I2C 从机地址（7位地址 0x52 左移1位） */
#define GY95_SAMPLE_RATE_REG 0x02U    /* 输出速率配置寄存器 */
#define GY95_YAW_REG         0x18U    /* 偏航角数据寄存器（2字节，低字节在前） */
#define GY95_POLL_PERIOD_MS  20U      /* 轮询周期 20ms */

/** @brief 当前缓存的 GY95 数据。 */
static Gy95Data_t g_gy95_data;
/** @brief 是否已经建立零参考角。 */
static uint8_t g_baseline_ready = 0U;
/** @brief 上电或置零后记录的参考偏航角。 */
static float g_baseline_yaw_deg = 0.0f;
/** @brief 上一次轮询 GY95 的时间。 */
static uint32_t g_last_poll_ms = 0U;

/**
 * @brief 软件 I2C 的最小时序延迟。
 */
static void gy95_delay(void)
{
    delay_us(GY95_I2C_DELAY_US);
}

/**
 * @brief 将角度归一化到 [-180, 180]。
 */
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

/**
 * @brief 将角度归一化到 [0, 360)。
 */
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

/**
 * @brief 产生软件 I2C 起始条件。
 *
 * @return u8 `1` 表示起始成功，`0` 表示总线状态异常。
 */
static u8 gy95_i2c_start(void)
{
    SDA_H();
    SCL_H();
    gy95_delay();

    /* 若总线已被拉低，说明当前不适合发起事务。 */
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

/**
 * @brief 产生软件 I2C 停止条件。
 */
static void gy95_i2c_stop(void)
{
    SDA_L();
    gy95_delay();
    SCL_H();
    gy95_delay();
    SDA_H();
    gy95_delay();
}

/**
 * @brief 发送 ACK 或 NACK。
 *
 * @param nack `0` 发送 ACK，`1` 发送 NACK。
 */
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

/**
 * @brief 等待从机 ACK。
 *
 * @return u8 `1` 表示收到 ACK，`0` 表示超时失败。
 */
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

/**
 * @brief 通过软件 I2C 发送一个字节。
 *
 * @param data 待发送字节。
 */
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

/**
 * @brief 通过软件 I2C 接收一个字节。
 *
 * @return u8 接收到的字节。
 */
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

/**
 * @brief 读取 GY95 的原始偏航角寄存器，并转换为角度值。
 *
 * @param yaw_deg 输出的偏航角指针，单位度。
 * @return uint8_t `1` 表示读取成功。
 */
static uint8_t gy95_read_raw_yaw(float *yaw_deg)
{
    u8 raw_bytes[2];
    int16_t raw_value;

    if ((yaw_deg == 0) || !Single_ReadI2C(GY95_SLAVE_ADDR, GY95_YAW_REG, raw_bytes, 2U))
    {
        return 0U;
    }

    /* GY95 当前以 0.01 度单位输出 16 位偏航角。 */
    raw_value = (int16_t)(((uint16_t)raw_bytes[1] << 8) | raw_bytes[0]);
    *yaw_deg = gy95_normalize_deg_360(((float)raw_value) / 100.0f);

    return 1U;
}

void GY95_input_Int(void)
{
    GPIO_InitTypeDef gpio_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* 中断脚当前工程没有实际使用，但保留配置接口便于后续扩展。 */
    gpio_init_structure.GPIO_Pin = GY95_INT_GPIO_PIN;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IPU;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GY95_GPIO_PORT, &gpio_init_structure);
}

void I2C_GY95_GPIO_Config(void)
{
    GPIO_InitTypeDef gpio_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* 软件 I2C 使用开漏输出，空闲态保持高电平。 */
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

    /* 最后一个字节发送 NACK，其余字节发送 ACK。 */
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

    /* 上电后先等待模块稳定，再设置输出速率。 */
    delay_ms(150);
    Single_WriteI2C_byte(GY95_SLAVE_ADDR, GY95_SAMPLE_RATE_REG, 2U);
    delay_ms(20);

    /* 初始化时顺便建立一次零参考角。 */
    GY95_start();
}

void gy95_zero_reference(void)
{
    /* 使用当前原始偏航角作为新的零点。 */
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

        /* 同步更新工程中保留的全局姿态变量。 */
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

    /* 相对航向 = 当前航向 - 参考航向，再归一化到 [-180, 180]。 */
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
    /* 对外返回 [0, 360) 范围内的相对航向。 */
    gy95_poll(millis());
    return gy95_normalize_deg_360(g_gy95_data.relative_yaw_deg);
}

float GY95_now_180(void)
{
    /* 对外返回 [-180, 180] 范围内的相对航向。 */
    gy95_poll(millis());
    return gy95_normalize_deg_180(g_gy95_data.relative_yaw_deg);
}
