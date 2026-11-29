
#ifndef CHASSIS_TASK_H
#define CHASSIS_TASK_H

#include "main.h"
#include "alg_pid.h"

/* ======================== 底盘几何参数 ======================== */

#define CHASSIS_WHEEL_RADIUS       40.0f
#define CHASSIS_POS_COUNT_PER_REV  65536.0f

#define CHASSIS_PI                 3.1415926f

#define CHASSIS_POS_TO_MM \
    (2.0f * CHASSIS_PI * CHASSIS_WHEEL_RADIUS / CHASSIS_POS_COUNT_PER_REV)

/* ======================== 底盘控制模式 ======================== */

typedef enum
{
    VELOCITY_MODE,
    POSITION_MODE,
    SPIN_DRIFT_MODE,
    ROTATE_MODE,
    CHASSIS_LOCK_MODE,
    CHASSIS_VISUAL_MODE
} Chassis_CtrlMode_e;
/* ======================== 底盘数据结构 ======================== */

typedef struct
{
    /* 位置 */
    float Px;
    float Py;

    volatile uint8_t position_near;
    volatile uint8_t position_reached;

    /* 控制模式 */
    Chassis_CtrlMode_e ctrlMode;

    /* 速度控制 */
    float setVx;
    float setVy;
    float setVw;

    float nowVx;
    float nowVy;

    /* 位置控制 */
    float setPx;
    float setPy;
    float setYaw;

    /* PID */
    PID_t PID_angle;
    PID_t PID_x;
    PID_t PID_y;

    /* 加减速控制 */
    uint16_t accel_count;
    uint16_t accel_K;

} chassis_t;

/* ======================== 全局变量 ======================== */

extern chassis_t chassis;

/* ======================== 任务接口 ======================== */

void Chassis_Task(void *argument);

#endif /* CHASSIS_TASK_H */
