#ifndef CHASSIS_VISUAL_H
#define CHASSIS_VISUAL_H

#include "main.h"
#include <stdbool.h>

/* ======================== 视觉定位目标 ======================== */

typedef enum
{
    CHASSIS_VISUAL_MATERIAL_TRAY  = 1U,  // 物料盘
    CHASSIS_VISUAL_COLOR_RING     = 2U,  // 色环
    CHASSIS_VISUAL_STACKING_RING  = 3U,  // 码垛时色环
    CHASSIS_VISUAL_RING_CALIB     = 4U,  // 色环粗校准
    CHASSIS_VISUAL_MATERIAL_BLOCK = 5U   // 单色物料块（配合 Chassis_Visual_SetBlockColor）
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

/* 设置 CHASSIS_VISUAL_MATERIAL_BLOCK 模式下追踪的物料颜色（Visual_Color 枚举，0~5） */
void Chassis_Visual_SetBlockColor(uint8_t color);

/* 启动视觉定位（非阻塞） */
void Chassis_Visual_Start(uint8_t target,
                          int x,
                          int y,
                          int z,
                          uint16_t delay);

/* 阻塞式视觉定位：启动 -> 等到位/超时 -> 可选延时 -> 返回是否成功到位 */
bool Chassis_Visual_Go(uint8_t target,
                       int x,
                       int y,
                       int z,
                       uint16_t delay);

/* 视觉精对准并在到位后反向刷新 OPS 场地坐标，清零累计误差 */
bool Chassis_Visual_CalibAndSync(uint8_t target,
                                 int px_x,
                                 int px_y,
                                 int px_z,
                                 float real_x,
                                 float real_y,
                                 float real_yaw);

/* 视觉定位周期更新 */
void Chassis_Visual_Update(void);

/* 停止视觉定位 */
void Chassis_Visual_Stop(void);

/* 获取视觉定位状态 */
Chassis_Visual_State_e Chassis_Visual_GetState(void);

#endif