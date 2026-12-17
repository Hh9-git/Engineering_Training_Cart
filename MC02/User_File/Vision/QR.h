#ifndef QR_H
#define QR_H

#include "main.h"

typedef struct
{
    uint8_t color[6];       // 0x01：六个颜色数据（1~6）
    uint8_t order[6];       // 0x08：六个放置顺序数据（1~3）

    uint8_t color_valid;    // 颜色数据有效标志
    uint8_t order_valid;    // 顺序数据有效标志

} QR_Task_t;

extern QR_Task_t QR_Task;

void QR_Init(void);

void QR_Color_Unpack(uint8_t *pData, uint16_t size);
void QR_Order_Unpack(uint8_t *pData, uint16_t size);

/* 阻塞等待扫码完成（内部周期请求，超时返回 0，成功返回 1） */
uint8_t QR_WaitTaskCode(uint32_t timeout_ms);

#endif