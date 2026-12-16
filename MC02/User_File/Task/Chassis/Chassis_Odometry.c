#include "Chassis_Odometry.h"
#include "dvc_ops.h"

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
