#include "QR.h"
#include "visual_request.h"
#include "bsp_buzzer.h"
#include "cmsis_os2.h"

QR_Task_t QR_Task;

void QR_Init(void)
{
    memset(&QR_Task, 0, sizeof(QR_Task));
}

// 0x01：二维码回传颜色（6 位，1~6）
void QR_Color_Unpack(uint8_t *pData, uint16_t size)
{
    if (pData == NULL ||
        size != 9 ||
        pData[0] != 0x66 ||
        pData[1] != 0x01 ||
        pData[8] != 0x77)
    {
        return;
    }

    memcpy(QR_Task.color, &pData[2], 6);

    QR_Task.color_valid = 1;
}

// 0x08：二维码回传放置顺序（6 位，1~3）
void QR_Order_Unpack(uint8_t *pData, uint16_t size)
{
    if (pData == NULL ||
        size != 9 ||
        pData[0] != 0x66 ||
        pData[1] != 0x08 ||
        pData[8] != 0x77)
    {
        return;
    }

    memcpy(QR_Task.order, &pData[2], 6);

    QR_Task.order_valid = 1;
}

uint8_t QR_WaitTaskCode(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    uint32_t last_req = 0U;

    QR_Init();

    while (!(QR_Task.order_valid && QR_Task.color_valid))
    {
        uint32_t now = HAL_GetTick();
        if ((now - last_req) >= 200U)
        {
            last_req = now;
            Visual_Request_QR();
        }
        if ((now - start) >= timeout_ms)
        {
            Visual_Request_Idle();
            return (uint8_t)(QR_Task.order_valid || QR_Task.color_valid);
        }
        osDelay(10U);
    }

    Visual_Request_Idle();
    Buzzer_Beep(2400U, 50U, 2U);  /* 扫码收齐 12 位提示音 */
    return 1U;
}