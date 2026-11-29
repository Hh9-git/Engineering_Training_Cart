#include "visual_instruction.h"
#include "visual_unpack.h"

/**
 * @brief 校验视觉指令帧
 */
static uint8_t Visual_CheckFrame(uint8_t *pData,
                                 uint16_t size,
                                 uint8_t cmd,
                                 uint16_t expected_size)
{
    return (pData != NULL &&
            size == expected_size &&
            pData[0] == 0x66U &&
            pData[1] == cmd &&
            pData[size - 1U] == 0x77U);
}


/**
 * @brief 处理物料盘中心坐标
 */
void Visual_TrayCenter_Instruction(uint8_t *pData, uint16_t size)
{
    if (!Visual_CheckFrame(pData, size, 0x02U, 7U))
        return;

    VIS_RX.tray_center_x =
        (int16_t)(((uint16_t)pData[2] << 8) | pData[3]);

    VIS_RX.tray_center_y =
        (int16_t)(((uint16_t)pData[4] << 8) | pData[5]);
}


/**
 * @brief 处理六种颜色物料坐标
 */
void Visual_BlockPosition_Instruction(uint8_t *pData, uint16_t size)
{
    if (!Visual_CheckFrame(pData, size, 0x03U, 8U))
        return;

    uint8_t color = pData[2];

    if (color >= COLOR_NUM)
        return;

    VIS_RX.block_x[color] =
        (int16_t)(((uint16_t)pData[3] << 8) | pData[4]);

    VIS_RX.block_y[color] =
        (int16_t)(((uint16_t)pData[5] << 8) | pData[6]);
}


/**
 * @brief 处理抓取物料指令
 */
void Visual_Grab_Instruction(uint8_t *pData, uint16_t size)
{
    if (!Visual_CheckFrame(pData, size, 0x04U, 4U))
        return;

    VIS_RX.grab_position = pData[2];
}


/**
 * @brief 处理色环校准位置
 */
void Visual_RingCalibration_Instruction(uint8_t *pData, uint16_t size)
{
    if (!Visual_CheckFrame(pData, size, 0x05U, 7U))
        return;

    VIS_RX.rgb_circle_x =
        (int16_t)(((uint16_t)pData[2] << 8) | pData[3]);

    VIS_RX.rgb_circle_y =
        (int16_t)(((uint16_t)pData[4] << 8) | pData[5]);
}


/**
 * @brief 处理放置色环物料指令
 */
void Visual_PutRing_Instruction(uint8_t *pData, uint16_t size)
{
    if (!Visual_CheckFrame(pData, size, 0x06U, 4U))
        return;

    VIS_RX.put_ring_position = pData[2];
}


/**
 * @brief 处理放置码垛物料指令
 */
void Visual_PutStack_Instruction(uint8_t *pData, uint16_t size)
{
    if (!Visual_CheckFrame(pData, size, 0x07U, 4U))
        return;

    VIS_RX.put_stack_position = pData[2];
}


