#ifndef VISUAL_INSTRUCTION_H
#define VISUAL_INSTRUCTION_H

#include "main.h"

/* 视觉指令处理接口 */

/* 物料盘中心坐标 */
void Visual_TrayCenter_Instruction(uint8_t *pData, uint16_t size);

/* 六种颜色物料坐标 */
void Visual_BlockPosition_Instruction(uint8_t *pData, uint16_t size);

/* 抓取位置指令 */
void Visual_Grab_Instruction(uint8_t *pData, uint16_t size);

/* 色环校准位置 */
void Visual_RingCalibration_Instruction(uint8_t *pData, uint16_t size);

/* 放置色环物料 */
void Visual_PutRing_Instruction(uint8_t *pData, uint16_t size);

/* 放置码垛物料 */
void Visual_PutStack_Instruction(uint8_t *pData, uint16_t size);

#endif /* VISUAL_INSTRUCTION_H */