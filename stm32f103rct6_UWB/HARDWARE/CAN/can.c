#include "can.h"
#include "uwb_can.h"

__IO CAN_t can = {0};

/**
 * @brief   CAN1_RX0 receive interrupt
 */
void USB_LP_CAN1_RX0_IRQHandler(void)
{
    CAN_Receive(CAN1, CAN_FIFO0, (CanRxMsg *)(&can.CAN_RxMsg));
    can.rxFrameFlag = true;

    /* Parse UWB data from standard CAN frames */
    uint32_t std_id = can.CAN_RxMsg.StdId;
    uint8_t *data = (uint8_t *)can.CAN_RxMsg.Data;
    uint8_t dlc = can.CAN_RxMsg.DLC;
    uwb_can_rx_frame(std_id, data, dlc);
}
