#include "hmi_console.h"

#include "dvc_ops.h"
#include "dvc_stepmotor.h"

#include "Chassis_control.h"
#include "Chassis_Odometry.h"
#include "Tower_control.h"
#include "Tower_action.h"
#include "QR.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>

/* ==================== 动作页点动参数 ==================== */
/* 首次测试请先架空车轮并断开机构动力 */
#define HMI_JOG_LIN_VEL          60.0f  /* 平移点动速度 */
#define HMI_JOG_ROT_VEL          30.0f  /* 旋转点动速度 */
#define HMI_LIFT_STEP_MM         15     /* 升降单次步进 mm */
#define HMI_LIFT_MIN_MM          20
#define HMI_LIFT_MAX_MM          140

/* ==================== 比赛页计数 ==================== */

volatile int hmi_grabbed_cnt = 0;
volatile int hmi_placed_cnt  = 0;

/* ==================== 内部状态 ==================== */

static int16_t s_hmi_lift_pos = 140;

/* ==================== 动作映射（非阻塞） ==================== */

static void HMI_Console_ActionCallback(HMI_Cmd_e cmd)
{
    switch (cmd)
    {
        case HMI_CMD_STOP:
            Chassis_Lock();
            break;

        case HMI_CMD_FWD:
            Chassis_Control_SetVisualVel(0.0f, HMI_JOG_LIN_VEL, 0.0f);
            break;

        case HMI_CMD_BACK:
            Chassis_Control_SetVisualVel(0.0f, -HMI_JOG_LIN_VEL, 0.0f);
            break;

        case HMI_CMD_LEFT:
            Chassis_Control_SetVisualVel(-HMI_JOG_LIN_VEL, 0.0f, 0.0f);
            break;

        case HMI_CMD_RIGHT:
            Chassis_Control_SetVisualVel(HMI_JOG_LIN_VEL, 0.0f, 0.0f);
            break;

        case HMI_CMD_ROT_L:
            Chassis_Control_SetVisualVel(0.0f, 0.0f, HMI_JOG_ROT_VEL);
            break;

        case HMI_CMD_ROT_R:
            Chassis_Control_SetVisualVel(0.0f, 0.0f, -HMI_JOG_ROT_VEL);
            break;

        case HMI_CMD_CLAW_OPEN:
            Tower_Claw_on();
            break;

        case HMI_CMD_CLAW_CLOSE:
            Tower_Claw_off();
            break;

        case HMI_CMD_LIFT_UP:
            if (s_hmi_lift_pos + HMI_LIFT_STEP_MM <= HMI_LIFT_MAX_MM)
            {
                s_hmi_lift_pos += HMI_LIFT_STEP_MM;
            }
            else
            {
                s_hmi_lift_pos = HMI_LIFT_MAX_MM;
            }
            Tower_SetLift_Pos(s_hmi_lift_pos, 2500, 220);
            break;

        case HMI_CMD_LIFT_DOWN:
            if (s_hmi_lift_pos - HMI_LIFT_STEP_MM >= HMI_LIFT_MIN_MM)
            {
                s_hmi_lift_pos -= HMI_LIFT_STEP_MM;
            }
            else
            {
                s_hmi_lift_pos = HMI_LIFT_MIN_MM;
            }
            Tower_SetLift_Pos(s_hmi_lift_pos, 2500, 220);
            break;

        default:
            break;
    }
}

/* ==================== 采集底盘实测数据（d0~d9） ==================== */

static void HMI_Console_BuildMeasured(int measured[10])
{
    static float    s_prev_yaw  = 0.0f;
    static uint32_t s_prev_tick = 0U;
    static int      s_yaw_rate  = 0;

    uint32_t now = HAL_GetTick();
    float yaw = Chassis_Odometry_GetYaw();

    if (s_prev_tick == 0U)
    {
        s_prev_tick = now;
        s_prev_yaw  = yaw;
    }
    else if ((now - s_prev_tick) >= 100U)
    {
        float dyaw = yaw - s_prev_yaw;
        while (dyaw > 180.0f)  dyaw -= 360.0f;
        while (dyaw < -180.0f) dyaw += 360.0f;

        float dt = (float)(now - s_prev_tick) * 0.001f;
        s_yaw_rate  = (int)lroundf(dyaw / dt);
        s_prev_yaw  = yaw;
        s_prev_tick = now;
    }

    const bsp_odom_data_t *odom = BSP_Odom_GetData();

    /* d0~d2: X(mm), Y(mm), 航向(度) */
    measured[0] = (int)lroundf(Chassis_Odometry_GetX());
    measured[1] = (int)lroundf(Chassis_Odometry_GetY());
    measured[2] = (int)lroundf(yaw);

    /* d3~d5: Vx(mm/s), Vy(mm/s), 角速度(度/s) — 与新 OPS 轴向映射一致 */
    measured[3] = (int)lroundf(odom->body_vy_mms);
    measured[4] = (int)lroundf(odom->body_vx_mms);
    measured[5] = s_yaw_rate;

    /* d6~d9: 左前(0x01), 右前(0x02), 左后(0x03), 右后(0x04)
     * 当前底盘轮询的是 S_CPOS 实时位置；若后续切为 S_VEL 转速可在此替换。 */
    measured[6] = (int)Emm_GetPosRaw(1U);
    measured[7] = (int)Emm_GetPosRaw(2U);
    measured[8] = (int)Emm_GetPosRaw(3U);
    measured[9] = (int)Emm_GetPosRaw(4U);
}

/* ==================== 构造比赛页任务码字符串 ==================== */

static void HMI_Console_BuildQrString(char *out, size_t out_size)
{
    if ((out == NULL) || (out_size == 0U))
    {
        return;
    }

    if (QR_Task.color_valid && QR_Task.order_valid)
    {
        /* 12 位全码按 match27 规则分 4 组填入 t0~t3：
         * t0=color[0..2](1~6), t1=order[0..2](1~3), t2=color[3..5](1~6), t3=order[3..5](1~3) */
        snprintf(out, out_size, "%u%u%u+%u%u%u+%u%u%u+%u%u%u",
                 (unsigned)QR_Task.color[0], (unsigned)QR_Task.color[1], (unsigned)QR_Task.color[2],
                 (unsigned)QR_Task.order[0], (unsigned)QR_Task.order[1], (unsigned)QR_Task.order[2],
                 (unsigned)QR_Task.color[3], (unsigned)QR_Task.color[4], (unsigned)QR_Task.color[5],
                 (unsigned)QR_Task.order[3], (unsigned)QR_Task.order[4], (unsigned)QR_Task.order[5]);
    }
    else if (QR_Task.color_valid)
    {
        snprintf(out, out_size, "%u%u%u+%u%u%u",
                 (unsigned)QR_Task.color[0], (unsigned)QR_Task.color[1], (unsigned)QR_Task.color[2],
                 (unsigned)QR_Task.color[3], (unsigned)QR_Task.color[4], (unsigned)QR_Task.color[5]);
    }
    else
    {
        out[0] = '\0';
    }
}

/* ==================== 对外接口 ==================== */

void HMI_Console_Init(void)
{
    HMI_Init();
    HMI_SetActionCallback(HMI_Console_ActionCallback);

    /* 默认锁定动作页（显示 LOCK）。
     * 首次架空车轮并确认急停、限位和超时可用后，可改为 true 允许调试。 */
    HMI_SetDebugAllowed(false);
}

void HMI_Console_Poll(void)
{
    int measured[10] = {0};
    char qr_str[32]  = {0};

    HMI_Console_BuildQrString(qr_str, sizeof(qr_str));

    if (Chassis_Odometry_IsReady())
    {
        HMI_Console_BuildMeasured(measured);
        HMI_Poll(measured, qr_str, hmi_grabbed_cnt, hmi_placed_cnt);
    }
    else
    {
        /* 定位未就绪或掉线时传 NULL，实时地图页会自动清点并显示 LOST */
        HMI_Poll(NULL, qr_str, hmi_grabbed_cnt, hmi_placed_cnt);
    }
}
