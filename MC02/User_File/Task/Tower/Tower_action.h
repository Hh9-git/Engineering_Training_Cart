#ifndef __TOWER_ACTION_H
#define __TOWER_ACTION_H

#include "main.h"

/* ==================== 动作类型 ==================== */
typedef enum
{
    TOWER_ACTION_IDLE = 0,
    TOWER_ACTION_RESET,
    TOWER_ACTION_MOVE,
    TOWER_ACTION_IDENTIFY,
    TOWER_ACTION_GRAB_GROUND,
    TOWER_ACTION_PUT_GROUND
} Tower_Action_Type_t;


/* ==================== 动作状态机接口 ==================== */

// 初始化动作模块
void Tower_Action_Init(void);

// 启动指定动作
void Tower_Action_Start(Tower_Action_Type_t action);

// 周期执行动作状态机
void Tower_Action_Run(void);

// 查询动作是否完成
uint8_t Tower_Action_IsFinished(void);

// 阻塞等待当前动作完成（供 Main_Task 调用）
void Tower_Action_Wait(void);

// 启动动作并等待完成（供 Main_Task 调用，无需手写 osDelay）
void Tower_Action_Do(Tower_Action_Type_t action);


/* ==================== 塔吊目标控制接口 ==================== */

// 更新塔吊三个机构的目标位置
void Tower_Target_Update(int16_t yaw,
                         int16_t lift,
                         int16_t telescope);

// 夹爪打开
void Tower_Claw_on(void);

// 夹爪闭合
void Tower_Claw_off(void);


void Tower_Reset_Posture(void);
void Tower_Identify_Posture(void);
void Tower_Move_Posture(void);
/* 地面抓取物料 */
void Tower_Grab_Ground(uint8_t position);

/* 非阻塞预转车上托盘到 1~3 号槽位（可提前与抓取/云台旋转并行执行） */
void Tower_Tray_SetSlot(uint8_t order);

void Tower_Put_Car(uint8_t order);

void Tower_Grab_Tray(uint8_t order);

void Tower_Put_Ground(uint8_t position);

/* 第二轮码垛放置到第一层物料上方（1左 2中 3右） */
void Tower_Put_Stack(uint8_t position);

/* 从原料区物料台抓取物料（再可接 Tower_Put_Car(order) 放入车上转盘） */
void Tower_Grab_Table(void);
void Tower_Grab_Table_ToCar(uint8_t order);

#endif