
#include "Debug_task.h"

#include "drv_usart.h"
#include "drv_can.h"

#include "dvc_stepmotor.h"
#include "dvc_hmi.h"
#include "dvc_yis320.h"
#include "dvc_remote.h"
#include "dvc_vofa.h"

#include "Chassis_task.h"
#include "Chassis_Odometry.h"

#include "bsp_ws2812.h"
#include "bsp_buzzer.h"

#include "usart.h"

#include "Chassis_visual.h"


/* ==================== 配置参数 ==================== */

#define DEBUG_HMI_REFRESH_MS     100U
#define DEBUG_RX_WATCHDOG_MS     500U
#define DEBUG_FEEDBACK_TIMEOUT   1000U


/* ==================== 内部函数声明 ==================== */

static void Debug_UpdateMotorFeedback(void);
static void Debug_UpdateHMI(void);
static void Debug_RxWatchdog(void);


/* ==================== 初始化 ==================== */

void Debug_Init(void)
{
    HMI_Init();
    SBUS_Init(Remote_Callback);
}


/* ==================== 电机反馈状态更新 ==================== */

/**
 * @brief 更新电机反馈状态，并显示 CAN 通信统计信息
 */
static void Debug_UpdateMotorFeedback(void)
{
    uint32_t now = HAL_GetTick();
    unsigned int live = 0U;

    /* 统计最近 1 秒内收到反馈的电机 */
    for (uint8_t i = 1U; i <= 6U; i++)
    {
        if (Emm_Feedback[i].valid &&
            (uint32_t)(now - Emm_Feedback[i].tick) < DEBUG_FEEDBACK_TIMEOUT)
        {
            live |= (1U << (i - 1U));
        }
    }

    /* 组织 CAN 状态信息 */
    char status[96];

    snprintf(status, sizeof(status),
             "R%lu/%lu/%lu/%lu %02X:%u L%X P%ld/%ld B%lu",
             (unsigned long)Emm_ReadReqTotal,
             (unsigned long)Emm_CanRxAll,
             (unsigned long)Emm_CanRxDrop,
             (unsigned long)can_tx_fail_cnt,
             (unsigned int)Emm_LastFrameData[0],
             (unsigned int)Emm_LastFrameDlc,
             live,
             (long)Emm_GetPosRaw(5),
             (long)Emm_GetPosRaw(6),
             (unsigned long)can_busoff_cnt);

    HMI_Send_String("name_yaw.txt", status);
}


/* ==================== HMI 数据刷新 ==================== */

/**
 * @brief 刷新串口屏显示数据
 */
static void Debug_UpdateHMI(void)
{
    /* 读取 5、6 号塔吊电机系统参数，轮流发送 */
    static const uint8_t tower_addr[2] = {5U, 6U};
    static uint8_t tower_idx = 0U;

    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U)
    {
        Emm_V5_Read_Sys_Params(tower_addr[tower_idx], S_CPOS);
        tower_idx ^= 1U;
    }

    /* 底盘位置与角度 */
    HMI_Send_Float("chassis_pos.val", chassis.Px);
    HMI_Send_Float("chassis_ang.val", IMU_getYaw());
    HMI_Send_Float("yaw_float.val", IMU_getYaw());

    HMI_Send_Float("pos_x.val", chassis.Px);
    HMI_Send_Float("pos_y.val", chassis.Py);

    /* 电机原始位置 */
    HMI_Send_Number("motor01.val", (int)Emm_GetPosRaw(1));
    HMI_Send_Number("motor02.val", (int)Emm_GetPosRaw(2));
    HMI_Send_Number("motor03.val", (int)Emm_GetPosRaw(3));
    HMI_Send_Number("motor04.val", (int)Emm_GetPosRaw(4));

    /* CAN 电机反馈状态 */
    Debug_UpdateMotorFeedback();
}


/* ==================== 接收看门狗 ==================== */

/**
 * @brief 定期检查串口接收状态
 */
static void Debug_RxWatchdog(void)
{
    IMU_RxWatchdog();
    HMI_RxWatchdog();
}


/* ==================== Debug 主任务 ==================== */

void Debug_Task(void *argument)
{
    (void)argument;

    uint32_t last_hmi = HAL_GetTick();
    uint32_t last_wd  = HAL_GetTick();

    Debug_Init();


    Chassis_Visual_Start(
    CHASSIS_VISUAL_MATERIAL_TRAY,
    100,    // 目标X
    200,    // 目标Y
    0,      // 目标角度
    0       // 延时
);
    for (;;)
    {
        /* 处理串口屏接收数据 */
        HMI_Process();

        /* 10Hz 刷新串口屏 */
        uint32_t now = HAL_GetTick();

        if ((uint32_t)(now - last_hmi) >= DEBUG_HMI_REFRESH_MS)
        {
            last_hmi = now;

            Debug_UpdateHMI();

            /* 遥控器数据发送至 VOFA */
            vofa_send_remote();
        }

        /* 任务延时 */
        osDelay(10U);

        /* 定期检查 UART 接收状态 */
        now = HAL_GetTick();

        if ((uint32_t)(now - last_wd) >= DEBUG_RX_WATCHDOG_MS)
        {
            last_wd = now;
            Debug_RxWatchdog();
        }
    }
}


/* ==================== 遥控器回调 ==================== */

/**
 * @brief 遥控器数据解码完成后的回调
 */
void Remote_Callback(void)
{
    /* 右摇杆控制底盘平移速度 */
    chassis.setVx =
        (float)(Remote_control_FS.Right_Y - 1024) * 0.1f;

    chassis.setVy =
        (float)(Remote_control_FS.Right_X - 1024) * 0.1f;

    /* 左摇杆控制底盘旋转速度 */
    chassis.setVw =
        (float)(Remote_control_FS.Left_X - 1024) * 0.001f;
}
