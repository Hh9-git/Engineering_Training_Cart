#include "QR.h"


QR_Task_t QR_Task;

void QR_Init(void)
{
    memset(&QR_Task, 0, sizeof(QR_Task));
}

// 0x01：二维码数据回传顺序
void QR_Order_Unpack(uint8_t *pData, uint16_t size)
{
    if (pData == NULL ||
        size != 9 ||
        pData[0] != 0x66 ||
        pData[1] != 0x01 ||
        pData[8] != 0x77)
    {
        return;
    }

    memcpy(QR_Task.order, &pData[2], 6);

    QR_Task.order_valid = 1;
}

// 0x08：二维码数据回传颜色
void QR_Color_Unpack(uint8_t *pData, uint16_t size)
{
    if (pData == NULL ||
        size != 9 ||
        pData[0] != 0x66 ||
        pData[1] != 0x08 ||
        pData[8] != 0x77)
    {
        return;
    }

    memcpy(QR_Task.color, &pData[2], 6);

    QR_Task.color_valid = 1;
}