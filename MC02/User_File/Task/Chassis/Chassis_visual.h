#ifndef CHASSIS_VISUAL_H
#define CHASSIS_VISUAL_H

#include "main.h"

/* ======================== 视觉定位目标 ======================== */

typedef enum
{
    CHASSIS_VISUAL_MATERIAL_TRAY = 1U,  // 物料盘
    CHASSIS_VISUAL_COLOR_RING    = 2U,  // 色环
    CHASSIS_VISUAL_STACKING_RING = 3U,  // 码垛时色环
    CHASSIS_VISUAL_RING_CALIB    = 4U   // 色环粗校准
} Chassis_Visual_Target_e;

/* ======================== 视觉定位状态 ======================== */

typedef enum
{
    CHASSIS_VISUAL_IDLE = 0U,       // 空闲
    CHASSIS_VISUAL_WAIT_DATA,       // 等待视觉数据
    CHASSIS_VISUAL_ADJUSTING,       // 视觉微调
    CHASSIS_VISUAL_FINISHED,        // 定位完成
    CHASSIS_VISUAL_ERROR            // 定位异常
} Chassis_Visual_State_e;

/* ======================== 对外接口 ======================== */

/* 视觉定位模块初始化 */
void Chassis_Visual_Init(void);

/* 启动视觉定位 */
void Chassis_Visual_Start(uint8_t target,
                          int x,
                          int y,
                          int z,
                          uint16_t delay);

/* 视觉定位周期更新 */
void Chassis_Visual_Update(void);

/* 停止视觉定位 */
void Chassis_Visual_Stop(void);

/* 获取视觉定位状态 */
Chassis_Visual_State_e Chassis_Visual_GetState(void);

#endif