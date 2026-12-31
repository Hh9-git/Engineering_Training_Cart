#include "Debug_task.h"

#include "drv_usart.h"
#include "drv_can.h"

#include "dvc_stepmotor.h"
#include "hmi_console.h"
#include "dvc_hc04.h"
#include "dvc_ops.h"
#include "dvc_remote.h"
#include "dvc_vofa.h"

#include "Chassis_task.h"
#include "Chassis_Odometry.h"
#include "Chassis_visual.h"
#include "Tower_control.h"

#include "bsp_ws2812.h"
#include "bsp_buzzer.h"

#include "usart.h"
#include <stdio.h>

/* ==================== 配置参数 ==================== */

#define DEBUG_POLL_PERIOD_MS     5U     /* 每 5 ms 轮询串口屏 / 蓝牙手柄 */
#define DEBUG_TOWER_POLL_MS      100U   /* 10 Hz 轮询 5/6 号塔吊电机 */
#define DEBUG_RX_WATCHDOG_MS     500U   /* 串口接收看门狗周期 */

/* ==================== 内部函数声明 ==================== */

static void Debug_PollTowerMotors(void);
static void Debug_RxWatchdog(void);

/* ==================== 初始化 ==================== */

void Debug_Init(void)
{
#if DEBUG_USE_BLUETOOTH
    HC04_Init(DEBUG_BT_BAUDRATE);
#else
    HMI_Console_Init();
#endif
    // SBUS_Init(Remote_Callback);
}

/* ==================== 轮询塔吊电机位置 ==================== */

static void Debug_PollTowerMotors(void)
{
    static const uint8_t tower_addr[2] = {5U, 6U};
    static uint8_t tower_idx = 0U;

    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U)
    {
        Emm_V5_Read_Sys_Params(tower_addr[tower_idx], S_CPOS);
        tower_idx ^= 1U;
    }
}

/* ==================== 接收看门狗 ==================== */

static void Debug_RxWatchdog(void)
{
    OPS_RxWatchdog();
#if DEBUG_USE_BLUETOOTH
    HC04_RxWatchdog();
#else
    HMI_RxWatchdog();
#endif
}

/* ==================== Debug 主任务 ==================== */

void Debug_Task(void *argument)
{
    (void)argument;

    uint32_t last_tower = HAL_GetTick();
    uint32_t last_wd    = HAL_GetTick();

    Debug_Init();

    for (;;)
    {
        uint32_t now = HAL_GetTick();

#if DEBUG_USE_BLUETOOTH
        /* 每 5 ms 处理蓝牙手柄指令并定时上报遥测 */
        HC04_Poll();
#else
        /* 每 5 ms 轮询 Console27 串口屏 */
        HMI_Console_Poll();
#endif

        /* 10 Hz 轮询 5/6 号塔吊电机位置 */
        if ((uint32_t)(now - last_tower) >= DEBUG_TOWER_POLL_MS)
        {
            last_tower = now;
            Debug_PollTowerMotors();
            // vofa_send_remote();
        }

        /* 定期检查 UART 接收状态 */
        if ((uint32_t)(now - last_wd) >= DEBUG_RX_WATCHDOG_MS)
        {
            last_wd = now;
            Debug_RxWatchdog();
        }

        osDelay(DEBUG_POLL_PERIOD_MS);
    }
}

/* ==================== 遥控器回调 ==================== */

void Remote_Callback(void)
{
    chassis.setVx = (float)(Remote_control_FS.Right_Y - 1024) * 0.1f;
    chassis.setVy = (float)(Remote_control_FS.Right_X - 1024) * 0.1f;
    chassis.setVw = (float)(Remote_control_FS.Left_X - 1024) * 0.001f;
}
