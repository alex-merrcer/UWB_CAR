#include "can.h"

#include "uwb_can.h"

__IO CAN_t can = {0};

uint8_t can_send_std(uint16_t std_id, const uint8_t *data, uint8_t len)
{
    uint8_t tx_mailbox;
    uint32_t timeout = 0x0000FFFFUL;
    uint8_t index;

    can.tx_msg.StdId = std_id;
    can.tx_msg.ExtId = 0U;
    can.tx_msg.IDE = CAN_Id_Standard;
    can.tx_msg.RTR = CAN_RTR_Data;
    can.tx_msg.DLC = (len > 8U) ? 8U : len;

    for (index = 0U; index < can.tx_msg.DLC; ++index)
    {
        can.tx_msg.Data[index] = data[index];
    }

    tx_mailbox = CAN_Transmit(CAN1, (CanTxMsg *)(&can.tx_msg));
    if (tx_mailbox == CAN_TxStatus_NoMailBox)
    {
        return 0U;
    }

    while ((CAN_TransmitStatus(CAN1, tx_mailbox) != CAN_TxStatus_Ok) && (timeout != 0U))
    {
        timeout--;
    }

    return (timeout != 0U) ? 1U : 0U;
}

void USB_LP_CAN1_RX0_IRQHandler(void)
{
    if (CAN_GetITStatus(CAN1, CAN_IT_FMP0) != RESET)
    {
        CAN_Receive(CAN1, CAN_FIFO0, (CanRxMsg *)(&can.rx_msg));
        can.rx_frame_flag = 1U;
        uwb_can_rx_frame(can.rx_msg.StdId, (const uint8_t *)can.rx_msg.Data, can.rx_msg.DLC);
        CAN_ClearITPendingBit(CAN1, CAN_IT_FMP0);
    }
}
