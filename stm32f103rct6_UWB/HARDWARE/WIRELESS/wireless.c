#include "wireless.h"
#include "pid_controller.h"

/* Protocol: [0xAA][cmd_type][data...][checksum]
 * cmd_type:
 *   0x01: Set target coordinate [X_H][X_L][Y_H][Y_L] (int16, cm)
 *   0x02: Stop
 *   0x03: Return to origin
 *   0x04: Start auto cruise
 */

#define WIRELESS_FRAME_MAX_LEN  16
#define WIRELESS_FRAME_HEADER   0xAA

static WirelessCmd_t g_wireless_cmd;
static uint8_t rx_buf[WIRELESS_FRAME_MAX_LEN];
static uint8_t rx_len = 0;
static uint8_t rx_state = 0;  /* 0=waiting header, 1=receiving data */

static uint8_t expected_len(uint8_t cmd_type)
{
    switch(cmd_type) {
        case 0x01: return 7;  /* header + cmd + X_H + X_L + Y_H + Y_L + checksum */
        case 0x02: return 4;  /* header + cmd + 0 + checksum */
        case 0x03: return 4;
        case 0x04: return 4;
        default: return 0;
    }
}

void wireless_init(void)
{
    g_wireless_cmd.cmd_type = 0;
    g_wireless_cmd.target_x = 0.0f;
    g_wireless_cmd.target_y = 0.0f;
    g_wireless_cmd.valid = 0;
    rx_state = 0;
    rx_len = 0;
}

/* Called from UART4 IRQ handler for each received byte */
void wireless_rx_byte(uint8_t data)
{
    if (rx_state == 0) {
        if (data == WIRELESS_FRAME_HEADER) {
            rx_buf[0] = data;
            rx_len = 1;
            rx_state = 1;
        }
    } else {
        if (rx_len < WIRELESS_FRAME_MAX_LEN) {
            rx_buf[rx_len] = data;
            rx_len++;
        } else {
            rx_state = 0;
            rx_len = 0;
            return;
        }

        uint8_t exp = expected_len(rx_buf[1]);
        if (exp > 0 && rx_len >= exp) {
            /* Verify checksum */
            uint8_t sum = 0;
            for (uint8_t i = 0; i < exp - 1; i++)
                sum += rx_buf[i];
            if (sum == rx_buf[exp - 1]) {
                /* Parse command */
                g_wireless_cmd.cmd_type = rx_buf[1];
                switch(rx_buf[1]) {
                    case 0x01: {
                        int16_t cx = (int16_t)((rx_buf[2] << 8) | rx_buf[3]);
                        int16_t cy = (int16_t)((rx_buf[4] << 8) | rx_buf[5]);
                        g_wireless_cmd.target_x = cx / 100.0f;
                        g_wireless_cmd.target_y = cy / 100.0f;
                        g_wireless_cmd.valid = 1;
                        break;
                    }
                    case 0x02:
                        g_wireless_cmd.valid = 0;
                        break;
                    case 0x03:
                        g_wireless_cmd.target_x = 0.0f;
                        g_wireless_cmd.target_y = 0.0f;
                        g_wireless_cmd.valid = 1;
                        break;
                    case 0x04:
                        g_wireless_cmd.valid = 1;
                        break;
                }
            }
            rx_state = 0;
            rx_len = 0;
        }
    }
}

/* Called from main loop */
void wireless_process(void)
{
    if (g_wireless_cmd.valid) {
        motion_control_set_target(g_wireless_cmd.target_x, g_wireless_cmd.target_y);
    }
}

WirelessCmd_t* wireless_get_cmd(void)
{
    return &g_wireless_cmd;
}
