#include "visual_request.h"
#include "drv_usart.h"

#define VISUAL_FRAME_HEAD  0x66U
#define VISUAL_FRAME_SIZE  4U

void Visual_Request_Send(Visual_RequestCmd_e cmd, uint8_t target)
{
    uint8_t tx_buf[VISUAL_FRAME_SIZE];

    tx_buf[0] = VISUAL_FRAME_HEAD;
    tx_buf[1] = (uint8_t)cmd;
    tx_buf[2] = target;
    tx_buf[3] = (uint8_t)(tx_buf[1] + tx_buf[2]);

    HAL_UART_Transmit(
        &huart1,
        tx_buf,
        VISUAL_FRAME_SIZE,
        100U
    );
}

void Visual_Request_Idle(void)
{
    Visual_Request_Send(VISUAL_CMD_IDLE, 0x00U);
}

void Visual_Request_QR(void)
{
    Visual_Request_Send(VISUAL_CMD_QR_CODE, 0x00U);
}

void Visual_Request_MaterialTray(void)
{
    Visual_Request_Send(VISUAL_CMD_MATERIAL_TRAY, 0x00U);
}

void Visual_Request_Material(uint8_t color)
{
    if (color >= 6U)
        return;

    Visual_Request_Send(VISUAL_CMD_MATERIAL, color);
}

void Visual_Request_ColorRing(void)
{
    Visual_Request_Send(VISUAL_CMD_COLOR_RING, 0x00U);
}

void Visual_Request_PlaceMaterial(void)
{
    Visual_Request_Send(VISUAL_CMD_PLACE_MATERIAL, 0x00U);
}

void Visual_Request_GrabMaterial(uint8_t num)
{
    Visual_Request_Send(VISUAL_CMD_GRAB_MATERIAL, num);
}

void Visual_Request_StackingRing(void)
{
    Visual_Request_Send(VISUAL_CMD_STACKING_RING, 0x00U);
}