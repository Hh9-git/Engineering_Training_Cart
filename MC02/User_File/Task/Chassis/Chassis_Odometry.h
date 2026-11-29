
#ifndef CHASSIS_ODOMETRY_H
#define CHASSIS_ODOMETRY_H

#include "Chassis_task.h"

/* ======================== 里程计数据结构 ======================== */

typedef struct
{
    /* 场地坐标系位置 */
    float Px;
    float Py;

    /* 底盘坐标系位移 */
    float dx_body;
    float dy_body;

    /* 场地坐标系位移 */
    float dx_field;
    float dy_field;

    /* 四个车轮位移 */
    float wheel_ds[4];

    /* 初始化标志 */
    uint8_t initialized;

} Chassis_Odometry_t;

/* ======================== 里程计接口 ======================== */

/**
 * @brief 里程计初始化
 */
void Chassis_Odometry_Init(void);

/**
 * @brief 里程计位置复位
 */
void Chassis_Odometry_Reset(void);

/**
 * @brief 更新里程计数据
 */
void Chassis_Odometry_Update(void);

/**
 * @brief 获取场地坐标系X位置
 */
float Chassis_Odometry_GetX(void);

/**
 * @brief 获取场地坐标系Y位置
 */
float Chassis_Odometry_GetY(void);

#endif /* CHASSIS_ODOMETRY_H */
