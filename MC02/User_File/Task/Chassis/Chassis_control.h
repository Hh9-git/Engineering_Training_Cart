
#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include "Chassis_task.h"

/* ======================== 底盘控制初始化 ======================== */

/**
 * @brief 底盘控制模块初始化
 */
void Chassis_Control_Init(void);

/* ======================== 周期控制接口 ======================== */

/**
 * @brief 轮询读取四个电机编码器
 */
void Chassis_Control_PollEncoder(void);

/**
 * @brief 执行一次底盘控制计算与电机输出
 */
void Chassis_Control_Update(void);

/* ======================== 基础运动控制 ======================== */

/**
 * @brief 场地坐标系速度控制，自动锁定当前航向
 * @param Vx X方向速度，mm/s
 * @param Vy Y方向速度，mm/s
 */
void Chassis_SetVel(float Vx, float Vy);

/**
 * @brief 设置 OPS 原始世界坐标系下的绝对目标位置
 * @param Px 目标X坐标，mm
 * @param Py 目标Y坐标，mm
 * @param Yaw 目标偏航角，degree
 */
void Chassis_SetPos(float Px, float Py, float Yaw);

/**
 * @brief 设置底盘旋转目标角度
 * @param target 目标角度，degree
 */
void Chassis_Rotate(float target);

/**
 * @brief 指定航向的平移控制
 * @param Vx X方向速度，mm/s
 * @param Vy Y方向速度，mm/s
 * @param Yaw 目标航向角，degree
 */
void Chassis_Drift(float Vx, float Vy, float Yaw);

/**
 * @brief 平移与持续旋转
 * @param Vx X方向速度，mm/s
 * @param Vy Y方向速度，mm/s
 * @param W 旋转控制量
 */
void Chassis_SpinDrift(float Vx, float Vy, float W);




/**
 * @brief 视觉闭环实时速度更新
 * @param Vx X方向速度，mm/s
 * @param Vy Y方向速度，mm/s
 * @param W 旋转控制量
 *
 * 注意：仅更新视觉控制目标，不重新初始化加速规划和PID
 */
void Chassis_Control_SetVisualVel(float Vx, float Vy, float W);
/**
 * @brief 锁定底盘
 */
void Chassis_Lock(void);

/* ======================== 位置运动接口 ======================== */

/**
 * @brief 阻塞式移动至目标位置，完全到位后返回
 */
void Chassis_Go_Pos(float x, float y, float yaw);

/**
 * @brief 阻塞式移动至目标位置，接近目标后返回
 */
void Chassis_Go_Pos_Near(float x, float y, float yaw);

/**
 * @brief 清除 PID 历史并重新读取定位，坐标原点由 OPS 管理
 */
void Chassis_ResetPos(void);

/* ======================== 控制辅助接口 ======================== */

/**
 * @brief 清除底盘PID历史状态
 */
void Chassis_clear(void);

#endif /* CHASSIS_CONTROL_H */
