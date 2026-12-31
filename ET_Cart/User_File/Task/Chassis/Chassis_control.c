
#include "Chassis_Control.h"
#include "Chassis_task.h"
#include "Chassis_Odometry.h"

#include "dvc_stepmotor.h"
#include "drv_can.h"
#include "bsp_buzzer.h"

#include <math.h>

/* ======================== 全局变量 ======================== */

uint8_t acc_vel = 250U;

chassis_t chassis = {0};

/* ======================== 模块内部变量 ======================== */

/* 正弦加减速起始速度 */
static float startVx = 0.0f;
static float startVy = 0.0f;

/* 位置到位稳定计数 */
static uint8_t position_stable_count = 0U;

/* 本次位置运动距离 */
static float move_distance_x = 0.0f;
static float move_distance_y = 0.0f;

/* ======================== 内部函数声明 ======================== */

static void Chassis_Control_SetMotion(float Vx,
                                      float Vy,
                                      float Yaw,
                                      float W,
                                      uint8_t mode);

static void Chassis_Control_AccelUpdate(void);
static void Chassis_Control_Move(int16_t Vx,
                                 int16_t Vy,
                                 int16_t W);

static void Chassis_Control_MotorSetVel(int16_t speed[4]);

/* ======================== 初始化 ======================== */

void Chassis_Control_Init(void)
{
    AttachInterrupt_FDCAN(&hfdcan1, ZDT_CAN_Callback);

    chassis.accel_K = 25U;
    chassis.ctrlMode = CHASSIS_LOCK_MODE;

    PID_Init(&chassis.PID_angle, 2.2f, 0.0f, 5.0f,
             125.0f, 20.0f);

    PID_Init(&chassis.PID_x, 1.8f, 0.0f, 3.0f,
             200.0f, 20.0f);

    PID_Init(&chassis.PID_y, 1.8f, 0.0f, 3.0f,
             200.0f, 20.0f);

    osDelay(10);
}

/* ======================== 编码器轮询 ======================== */

void Chassis_Control_PollEncoder(void)
{
    static const uint8_t k_wheel_addr[4] = {1U, 2U, 3U, 4U};
    static uint8_t idx = 0U;

    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U)
    {
        Emm_V5_Read_Sys_Params(k_wheel_addr[idx], S_CPOS);
        idx = (uint8_t)((idx + 1U) & 3U);
    }
}

/* ======================== 运动参数设置 ======================== */

static void Chassis_Control_SetMotion(float Vx,
                                      float Vy,
                                      float Yaw,
                                      float W,
                                      uint8_t mode)
{
    startVx = chassis.nowVx;
    startVy = chassis.nowVy;

    chassis.setVx = Vx;
    chassis.setVy = Vy;

    chassis.setYaw = Yaw;
    chassis.setVw = W;

    chassis.accel_count = 0U;
    chassis.accel_K = 20U;

    chassis.ctrlMode = mode;

    Chassis_clear();
}

/* ======================== 加减速规划（慢加速、快减速） ======================== */

/* 单轴非对称斜坡限幅：起步柔和防打滑，进站/拐角刹车快防超调 */
static float Chassis_RampAxis(float now_v, float set_v, float max_acc, float max_dec)
{
    float diff = set_v - now_v;
    /* 同向加速用 max_acc，减速或反向刹车用 max_dec */
    bool is_accel = (now_v * diff > 0.0f) || (now_v == 0.0f && diff != 0.0f);
    float step = is_accel ? max_acc : max_dec;

    if (diff > step)
        return now_v + step;
    if (diff < -step)
        return now_v - step;
    return set_v;
}

static void Chassis_Control_AccelUpdate(void)
{
    if (chassis.accel_K == 0U)
    {
        chassis.nowVx = chassis.setVx;
        chassis.nowVy = chassis.setVy;
        return;
    }

    /* 位置模式下每拍实时限加速度：起步 0->200 约 25 拍，刹车快 3 倍不拖尾 */
    if (chassis.ctrlMode == POSITION_MODE)
    {
        chassis.nowVx = Chassis_RampAxis(chassis.nowVx, chassis.setVx, 8.0f, 25.0f);
        chassis.nowVy = Chassis_RampAxis(chassis.nowVy, chassis.setVy, 8.0f, 25.0f);
        return;
    }

    if (chassis.accel_count < chassis.accel_K)
    {
        chassis.accel_count++;

        float t = 0.5f - 0.5f * cosf(
            CHASSIS_PI * (float)chassis.accel_count /
            (float)chassis.accel_K
        );

        chassis.nowVx = startVx +
                        (chassis.setVx - startVx) * t;

        chassis.nowVy = startVy +
                        (chassis.setVy - startVy) * t;
    }
    else
    {
        chassis.nowVx = chassis.setVx;
        chassis.nowVy = chassis.setVy;
    }
}

/* ======================== 底盘控制更新 ======================== */

void Chassis_Control_Update(void)
{
    /* 定位未就绪、掉线或锁定时输出零速。 */
    if (!Chassis_Odometry_IsReady() || chassis.ctrlMode == CHASSIS_LOCK_MODE)
    {
        Chassis_Control_Move(0, 0, 0);
        return;
    }

    float yaw = Chassis_Odometry_GetYaw();
    float theta = yaw * CHASSIS_PI / 180.0f;

    float Vx;
    float Vy;
    float W;

    /* ---------- 纯旋转模式 ---------- */

    if (chassis.ctrlMode == ROTATE_MODE)
    {
        float yaw_error = chassis.setYaw - yaw;

        while (yaw_error > 180.0f)
            yaw_error -= 360.0f;

        while (yaw_error < -180.0f)
            yaw_error += 360.0f;

        W = PID_Calc(&chassis.PID_angle, 0.0f, yaw_error);

        if (fabsf(yaw_error) < 0.5f)
        {
            W = 0.0f;
        }

        Chassis_Control_Move(0, 0, (int16_t)W);
        return;
    }

    /* ---------- 位置模式 ---------- */

    if (chassis.ctrlMode == POSITION_MODE)
    {
        float error_x = chassis.setPx - chassis.Px;
        float error_y = chassis.setPy - chassis.Py;

        /* 位置 PID */
        chassis.setVx = PID_Calc(&chassis.PID_x, 0.0f, error_x);
        chassis.setVy = PID_Calc(&chassis.PID_y, 0.0f, error_y);

        /* 短距离移动限速 */
        if (move_distance_x < 500.0f)
        {
            chassis.setVx = fmaxf(-80.0f,
                                  fminf(chassis.setVx, 80.0f));
        }

        if (move_distance_y < 500.0f)
        {
            chassis.setVy = fmaxf(-80.0f,
                                  fminf(chassis.setVy, 80.0f));
        }

        /* 航向角误差 */
        float yaw_error = chassis.setYaw - yaw;

        while (yaw_error > 180.0f)
            yaw_error -= 360.0f;

        while (yaw_error < -180.0f)
            yaw_error += 360.0f;

        W = PID_Calc(&chassis.PID_angle, 0.0f, yaw_error);
        if (fabsf(yaw_error) < 0.5f)
        {
            W = 0.0f;
        }

        /* 接近目标点判定 */
        if (fabsf(error_x) < 50.0f &&
            fabsf(error_y) < 50.0f &&
            fabsf(yaw_error) < 10.0f)
        {
            chassis.position_near = 1U;
        }
        else
        {
            chassis.position_near = 0U;
        }

        /* 精停区：由 PID(Kp+Kd) 自然线性减速，去掉 130 mm 处的阶跃硬限速 */
        if (fabsf(error_x) < 5.0f)
        {
            chassis.setVx = 0.0f;
        }

        if (fabsf(error_y) < 5.0f)
        {
            chassis.setVy = 0.0f;
        }

        /* 加减速规划 */
        Chassis_Control_AccelUpdate();

        /* 连续稳定判定 */
        if (fabsf(error_x) < 5.0f &&
            fabsf(error_y) < 5.0f &&
            fabsf(yaw_error) < 1.0f &&
            fabsf(chassis.nowVx) < 2.0f &&
            fabsf(chassis.nowVy) < 2.0f)
        {
            if (position_stable_count < 10U)
                position_stable_count++;

            if (position_stable_count >= 10U)
            {
                chassis.position_reached = 1U;
            }
        }
        else
        {
            position_stable_count = 0U;
            chassis.position_reached = 0U;
        }

        /* 到位稳定后直接输出零速，消除死区边缘微抖 */
        if (chassis.position_reached)
        {
            Chassis_Control_Move(0, 0, 0);
            return;
        }

    /* 正确写法：场地坐标系转车体坐标系 */
Vx =  chassis.nowVx * cosf(theta)
    + chassis.nowVy * sinf(theta);

Vy = -chassis.nowVx * sinf(theta)
    + chassis.nowVy * cosf(theta);

        Chassis_Control_Move((int16_t)Vx,
                             (int16_t)Vy,
                             (int16_t)W);

        return;
    }



    /* ---------- 视觉速度模式 ---------- */
if (chassis.ctrlMode == CHASSIS_VISUAL_MODE)
{
    Chassis_Control_AccelUpdate();

    Chassis_Control_Move((int16_t)chassis.nowVx,
                         (int16_t)chassis.nowVy,
                         (int16_t)chassis.setVw);
    return;
}

    /* ---------- 普通速度模式 ---------- */

    Chassis_Control_AccelUpdate();

    Vx = chassis.nowVx * cosf(theta)
       + chassis.nowVy * sinf(theta);

    Vy = -chassis.nowVx * sinf(theta)
       + chassis.nowVy * cosf(theta);

    if (chassis.ctrlMode == VELOCITY_MODE)
    {
        float error = chassis.setYaw - yaw;

        while (error > 180.0f)
            error -= 360.0f;

        while (error < -180.0f)
            error += 360.0f;

        W = PID_Calc(&chassis.PID_angle, 0.0f, error);
    }
else if (chassis.ctrlMode == SPIN_DRIFT_MODE ||
         chassis.ctrlMode == CHASSIS_VISUAL_MODE)
{
    W = chassis.setVw;
}
else
{
    W = 0.0f;
}
    Chassis_Control_Move((int16_t)Vx,
                         (int16_t)Vy,
                         (int16_t)W);
}

/* ======================== 麦轮速度分配 ======================== */

static void Chassis_Control_Move(int16_t Vx,
                                 int16_t Vy,
                                 int16_t W)
{
    int16_t speed[4];

    speed[0] = +Vx + Vy - W;
    speed[1] = -Vx + Vy + W;
    speed[2] = -Vx + Vy - W;
    speed[3] = +Vx + Vy + W;

    Chassis_Control_MotorSetVel(speed);
}

/* ======================== 电机速度发送 ======================== */

static void Chassis_Control_MotorSetVel(int16_t speed[4])
{
    if (speed[0] >= 0)
        Emm_V5_Vel_Control(1, 0, speed[0], acc_vel, true);
    else
        Emm_V5_Vel_Control(1, 1, -speed[0], acc_vel, true);

    osDelay(1);

    if (speed[1] >= 0)
        Emm_V5_Vel_Control(2, 1, speed[1], acc_vel, true);
    else
        Emm_V5_Vel_Control(2, 0, -speed[1], acc_vel, true);

    osDelay(1);

    if (speed[2] >= 0)
        Emm_V5_Vel_Control(3, 0, speed[2], acc_vel, true);
    else
        Emm_V5_Vel_Control(3, 1, -speed[2], acc_vel, true);

    osDelay(1);

    if (speed[3] >= 0)
        Emm_V5_Vel_Control(4, 1, speed[3], acc_vel, true);
    else
        Emm_V5_Vel_Control(4, 0, -speed[3], acc_vel, true);

    osDelay(1);

    Emm_V5_Synchronous_motion(0);
}

/* ======================== 位置重置 ======================== */

void Chassis_ResetPos(void)
{
    Chassis_Odometry_Reset();

    Chassis_clear();
}

/* ======================== 速度控制接口 ======================== */

void Chassis_SetVel(float Vx, float Vy)
{
    Chassis_Control_SetMotion(Vx, Vy,
                              Chassis_Odometry_GetYaw(), 0.0f,
                              VELOCITY_MODE);
}

/* ======================== 位置控制接口 ======================== */

void Chassis_SetPos(float Px, float Py, float Yaw)
{
    /* 先更新目标，再清零标志，防止高优先级 Chassis_Task 抢占误判提前到位 */
    chassis.setPx = Px;
    chassis.setPy = Py;
    chassis.setYaw = Yaw;

    move_distance_x = fabsf(Px - chassis.Px);
    move_distance_y = fabsf(Py - chassis.Py);

    position_stable_count = 0U;
    chassis.position_near = 0U;
    chassis.position_reached = 0U;

    chassis.ctrlMode = POSITION_MODE;

    startVx = chassis.nowVx;
    startVy = chassis.nowVy;

    chassis.accel_count = 0U;

    /* 清除位置 PID 历史状态 */
    chassis.PID_x.err[0] = 0;
    chassis.PID_x.err[1] = 0;
    chassis.PID_x.Iout = 0;
    chassis.PID_x.out = 0;

    chassis.PID_y.err[0] = 0;
    chassis.PID_y.err[1] = 0;
    chassis.PID_y.Iout = 0;
    chassis.PID_y.out = 0;

    /* 清除航向 PID 历史状态 */
    chassis.PID_angle.err[0] = 0;
    chassis.PID_angle.err[1] = 0;
    chassis.PID_angle.Iout = 0;
    chassis.PID_angle.out = 0;
}

/* ======================== PID 清零 ======================== */

void Chassis_clear(void)
{
    chassis.PID_x.err[0] = chassis.PID_x.err[1] = 0;
    chassis.PID_y.err[0] = chassis.PID_y.err[1] = 0;
    chassis.PID_angle.err[0] = chassis.PID_angle.err[1] = 0;

    chassis.PID_x.Iout = chassis.PID_x.out = 0;
    chassis.PID_y.Iout = chassis.PID_y.out = 0;
    chassis.PID_angle.Iout = chassis.PID_angle.out = 0;
}

/* ======================== 旋转控制接口 ======================== */

void Chassis_Rotate(float target)
{
    chassis.setYaw = target;

    chassis.ctrlMode = ROTATE_MODE;

    chassis.setVx = 0.0f;
    chassis.setVy = 0.0f;
    chassis.nowVx = 0.0f;
    chassis.nowVy = 0.0f;

    Chassis_clear();
}

/* ======================== 锁定底盘 ======================== */

void Chassis_Lock(void)
{
    chassis.setVx = 0.0f;
    chassis.setVy = 0.0f;
    chassis.setVw = 0.0f;

    chassis.nowVx = 0.0f;
    chassis.nowVy = 0.0f;

    startVx = 0.0f;
    startVy = 0.0f;

    chassis.accel_count = 0U;

    Chassis_clear();

    chassis.ctrlMode = CHASSIS_LOCK_MODE;
}

/* ======================== 漂移控制接口 ======================== */

void Chassis_Drift(float Vx, float Vy, float Yaw)
{
    Chassis_Control_SetMotion(Vx, Vy,
                              Yaw, 0.0f,
                              VELOCITY_MODE);
}

/* ======================== 自旋漂移接口 ======================== */

void Chassis_SpinDrift(float Vx, float Vy, float W)
{
    Chassis_Control_SetMotion(Vx, Vy,
                              Chassis_Odometry_GetYaw(), W,
                              SPIN_DRIFT_MODE);
}




/**
 * @brief 视觉闭环实时速度更新
 * @param Vx X方向速度，mm/s
 * @param Vy Y方向速度，mm/s
 * @param W 旋转控制量
 */
void Chassis_Control_SetVisualVel(float Vx, float Vy, float W)
{
    /* 首次进入视觉模式时初始化 */
    if (chassis.ctrlMode != CHASSIS_VISUAL_MODE)
    {
        startVx = chassis.nowVx;
        startVy = chassis.nowVy;

        chassis.accel_count = 0U;
        chassis.accel_K = 20U;

        Chassis_clear();
    }

    /* 更新视觉控制目标 */
    chassis.setVx = Vx;
    chassis.setVy = Vy;
    chassis.setVw = W;

    chassis.ctrlMode = CHASSIS_VISUAL_MODE;
}


/* ======================== 阻塞式位置控制 ======================== */

void Chassis_Go_Pos(float x, float y, float yaw)
{
    Chassis_SetPos(x, y, yaw);

    while (!chassis.position_reached)
    {
        osDelay(1);
    }

    Buzzer_Beep(1800U, 60U, 1U);  /* 精停到位提示音 */
}

/* ======================== 接近目标点控制 ======================== */

void Chassis_Go_Pos_Near(float x, float y, float yaw)
{
    Chassis_SetPos(x, y, yaw);

    while (!chassis.position_near)
    {
        osDelay(1);
    }
}
