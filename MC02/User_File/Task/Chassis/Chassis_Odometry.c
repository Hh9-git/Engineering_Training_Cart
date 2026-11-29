
#include "Chassis_Odometry.h"

#include "dvc_stepmotor.h"
#include "dvc_yis320.h"

#include <math.h>

/* ======================== 模块内部变量 ======================== */

/* 四个电机上一次的位置反馈 */
static int32_t motor_last_pos[4] = {0};

/* 四个电机上一次的反馈序号 */
static uint32_t motor_last_seq[4] = {0};

/*
 * 编码器位置方向补偿
 *
 * 2、4号电机在 Chassis_Control_MotorSetVel()
 * 中的驱动方向与1、3号电机相反，
 * 因此需要对位置反馈进行方向补偿。
 */
static const int8_t motor_pos_dir[4] =
{
    +1, -1, +1, -1
};

/* 里程计数据 */
static Chassis_Odometry_t odom = {0};

/* ======================== 初始化 ======================== */

void Chassis_Odometry_Init(void)
{
    odom = (Chassis_Odometry_t){0};

    for (uint8_t i = 0U; i < 4U; i++)
    {
        motor_last_pos[i] = 0;
        motor_last_seq[i] = 0U;
    }
}

/* ======================== 位置复位 ======================== */

void Chassis_Odometry_Reset(void)
{
    odom.Px = 0.0f;
    odom.Py = 0.0f;

    odom.dx_body = 0.0f;
    odom.dy_body = 0.0f;

    odom.dx_field = 0.0f;
    odom.dy_field = 0.0f;

    for (uint8_t i = 0U; i < 4U; i++)
    {
        odom.wheel_ds[i] = 0.0f;
    }

    /*
     * 下一次更新只记录编码器当前位置，
     * 不计算复位前的累计位移。
     */
    odom.initialized = 0U;
}

/* ======================== 里程计更新 ======================== */

void Chassis_Odometry_Update(void)
{
    int32_t pos[4];
    uint32_t seq[4];

    /* ---------- 1. 获取四个电机反馈 ---------- */

    for (uint8_t i = 0U; i < 4U; i++)
    {
        uint8_t id = (uint8_t)(i + 1U);

        /* 检查反馈是否有效 */
        if (!Emm_Feedback[id].valid)
        {
            return;
        }

        pos[i] = Emm_Feedback[id].pos_raw;
        seq[i] = Emm_Feedback[id].seq;

        /* 检查反馈是否超时 */
        if ((HAL_GetTick() - Emm_Feedback[id].tick) > 100U)
        {
            return;
        }
    }

    /* ---------- 2. 检查反馈是否全部更新 ---------- */

    for (uint8_t i = 0U; i < 4U; i++)
    {
        if (seq[i] == motor_last_seq[i])
        {
            return;
        }
    }

    /* ---------- 3. 首次更新记录编码器初始位置 ---------- */

    if (!odom.initialized)
    {
        for (uint8_t i = 0U; i < 4U; i++)
        {
            motor_last_pos[i] = pos[i];
            motor_last_seq[i] = seq[i];
        }

        odom.initialized = 1U;
        return;
    }

    /* ---------- 4. 计算四轮实际位移 ---------- */

    for (uint8_t i = 0U; i < 4U; i++)
    {
        int64_t delta = (int64_t)pos[i] - motor_last_pos[i];

        odom.wheel_ds[i] =
            (float)delta * CHASSIS_POS_TO_MM * motor_pos_dir[i];

        motor_last_pos[i] = pos[i];
        motor_last_seq[i] = seq[i];
    }

    /*
     * ---------- 5. 四轮位移反解底盘位移 ----------
     *
     * 与 Chassis_Control_Move() 中的麦轮速度分配对应：
     *
     * s0 = +Vx + Vy - W
     * s1 = -Vx + Vy + W
     * s2 = -Vx + Vy - W
     * s3 = +Vx + Vy + W
     *
     * 反解：
     *
     * dx_body = (s0 - s1 - s2 + s3) / 4
     * dy_body = (s0 + s1 + s2 + s3) / 4
     *
     */

    odom.dx_body =
        (odom.wheel_ds[0]
       - odom.wheel_ds[1]
       - odom.wheel_ds[2]
       + odom.wheel_ds[3]) * 0.25f;

    odom.dy_body =
        (odom.wheel_ds[0]
       + odom.wheel_ds[1]
       + odom.wheel_ds[2]
       + odom.wheel_ds[3]) * 0.25f;

    /* ---------- 6. 根据 IMU 航向角转换到场地坐标系 ---------- */

    float yaw = IMU_getYaw() * CHASSIS_PI / 180.0f;

    odom.dx_field =
        odom.dx_body * cosf(yaw)
      - odom.dy_body * sinf(yaw);

    odom.dy_field =
        odom.dx_body * sinf(yaw)
      + odom.dy_body * cosf(yaw);

    /* ---------- 7. 累加场地坐标系位置 ---------- */

    odom.Px += odom.dx_field;
    odom.Py += odom.dy_field;
}

/* ======================== 位置读取接口 ======================== */

float Chassis_Odometry_GetX(void)
{
    return odom.Px;
}

float Chassis_Odometry_GetY(void)
{
    return odom.Py;
}
