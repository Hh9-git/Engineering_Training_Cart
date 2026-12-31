#include "Chassis_Odometry.h"
#include "dvc_ops.h"
#include "bsp_buzzer.h"
#include "cmsis_os2.h"

#define OPS_SETTLE_MS 2000U

/* 当前控制周期的 OPS 原始定位帧，单位 mm、度。 */
static OPS_Pose pose;
static uint32_t settle_start;
static bool settling;
static bool settled;
static volatile bool ready;

void Chassis_Odometry_Init(void)
{
    settled = false;
    Chassis_Odometry_Reset();
}

void Chassis_Odometry_Reset(void)
{
    /* 原点由 OPS 管理，复位时等待新的有效读数。 */
    ready = false;
    settling = false;
}

void Chassis_Odometry_Update(void)
{
    if (!OPS_ReadPose(&pose))
    {
        ready = false;
        settling = false;
        return;
    }

    /* 静置期间也显示原始读数，仅限制底盘运动。 */
    if (!settled)
    {
        if (!settling)
        {
            settle_start = pose.tick;
            settling = true;
        }
        settled = pose.tick - settle_start >= OPS_SETTLE_MS;
    }
    ready = settled;
}

bool Chassis_Odometry_IsReady(void)
{
    return ready;
}

void Chassis_Odometry_WaitReady(void)
{
    while (!ready)
    {
        osDelay(10U);
    }
    Buzzer_Beep(1200U, 80U, 1U);  /* OPS 就绪提示音 */
}

/* 视觉校准后用场地真实坐标反向重设 OPS（自动按当前轴向映射换算为 OPS 原始坐标） */
bool Chassis_Odometry_SetPose(float x_mm, float y_mm, float yaw_deg)
{
    /* 当前映射：场地 X = OPS 原始 Y，场地 Y = OPS 原始 X，场地 Yaw = OPS 原始 Yaw */
    bool ok = OPS_SetRawPose(y_mm, x_mm, yaw_deg);
    if (ok)
    {
        pose.x_mm    = y_mm;
        pose.y_mm    = x_mm;
        pose.yaw_deg = yaw_deg;
    }
    return ok;
}

float Chassis_Odometry_GetX(void)
{
    /* 实测向右移动(+X)时 OPS 原始 y_mm 增大 */
    return pose.y_mm;
}

float Chassis_Odometry_GetY(void)
{
    /* 实测向前移动(+Y)时 OPS 原始 x_mm 增大 */
    return pose.x_mm;
}

float Chassis_Odometry_GetYaw(void)
{
    /* 实测逆时针旋转(+Yaw)时 OPS 原始 yaw_deg 增大 */
    return pose.yaw_deg;
}
