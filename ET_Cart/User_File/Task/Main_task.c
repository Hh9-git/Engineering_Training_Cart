#include "Main_task.h"

#include "Chassis_control.h"
#include "Chassis_Odometry.h"
#include "Chassis_visual.h"
#include "Tower_action.h"
#include "QR.h"
#include "visual_unpack.h"
#include "hmi_console.h"
#include "Debug_task.h"
#include "bsp_buzzer.h"

void Main_Init(void)
{
    Buzzer_Init();
}

/* 按二维码第 round 轮（1 或 2）颜色代码（QR_Task.color[base+i]，1~6），依次从物料台抓 3 个放托盘 1~3 号位 */
static void Main_GrabTableByQR(uint8_t round, int lock_yaw)
{
    uint8_t base = (round > 1U) ? 3U : 0U;

    for (uint8_t i = 0U; i < 3U; i++)
    {
        uint8_t code = QR_Task.color[base + i];
        if (code < 1U || code > COLOR_NUM)
            continue;

        Tower_Action_Do(TOWER_ACTION_IDENTIFY);
        Tower_Tray_SetSlot((uint8_t)(i + 1U));  /* 视觉对准期间提前转好托盘 */
        Chassis_Visual_SetBlockColor((uint8_t)(code - 1U));
        Chassis_Visual_Go(CHASSIS_VISUAL_MATERIAL_BLOCK, 400, 300, lock_yaw, 200U);

        Chassis_Lock();
        Tower_Grab_Table_ToCar((uint8_t)(i + 1U));
        hmi_grabbed_cnt++;
    }
}

/* 依次从车上托盘 1~3 号槽位取料，按 pos[0..2]（1左 2中 3右）放到地面或码垛 */
static void Main_PutGroundByOrder(const uint8_t pos[3], bool is_stack)
{
    for (uint8_t i = 0U; i < 3U; i++)
    {
        if (pos[i] < 1U || pos[i] > 3U)
            continue;

        Tower_Grab_Tray((uint8_t)(i + 1U));
        if (is_stack)
            Tower_Put_Stack(pos[i]);
        else
            Tower_Put_Ground(pos[i]);
        hmi_placed_cnt++;
    }
}

/* 按 pos[0..2]（1左 2中 3右）依次从地面抓回物料，放回车上托盘 1~3 号槽位 */
static void Main_GrabGroundByOrder(const uint8_t pos[3])
{
    for (uint8_t i = 0U; i < 3U; i++)
    {
        if (pos[i] < 1U || pos[i] > 3U)
            continue;

        Tower_Tray_SetSlot((uint8_t)(i + 1U));  /* 地面抓取前提前转好托盘 */
        Tower_Grab_Ground(pos[i]);
        Tower_Put_Car((uint8_t)(i + 1U));
    }
}

static void Main_RunRound(uint8_t round)
{
    uint8_t base = (round > 1U) ? 3U : 0U;
    const uint8_t *order = &QR_Task.order[base];

    if (round > 1U)
    {
        Tower_Action_Start(TOWER_ACTION_MOVE);
        Chassis_Go_Pos_Near(-1900, 1900, 180);
        Chassis_Go_Pos_Near(-1900, 1900, 90);
        Tower_Action_Wait();
    }

    /* 1. 原料区：到位 -> 按二维码颜色依次抓 3 个放托盘 */
    Tower_Action_Start(TOWER_ACTION_IDENTIFY);
    Chassis_Go_Pos(-1050, 1900, 90);
    Tower_Action_Wait();
    Main_GrabTableByQR(round, 90);

    /* 2. 粗加工区：色环对准并同步 OPS -> 放地面 3 个 -> 抓回托盘 3 个 */
    Tower_Action_Start(TOWER_ACTION_MOVE);
    Chassis_Go_Pos_Near(-1050, 1900, 0);
    Chassis_Go_Pos_Near(-1050, 200, 0);
    Tower_Action_Wait();

    Tower_Action_Start(TOWER_ACTION_IDENTIFY);
    Chassis_Go_Pos(-1050, 200, -90);
    Tower_Action_Wait();
    Chassis_Visual_Go(CHASSIS_VISUAL_COLOR_RING, 400, 300, -90, 100U);
    Chassis_Lock();
    Main_PutGroundByOrder(order, false);
    Main_GrabGroundByOrder(order);

    /* 3. 暂存区：第 1 轮色环对准放地面，第 2 轮码垛指令(0x07)对准码垛 */
    Tower_Action_Start(TOWER_ACTION_MOVE);
    Chassis_Go_Pos_Near(-1900, 200, -90);
    Chassis_Go_Pos_Near(-1900, 200, 180);
    Tower_Action_Wait();

    Tower_Action_Start(TOWER_ACTION_IDENTIFY);
    Chassis_Go_Pos(-1900, 1065, 180);
    Tower_Action_Wait();
    Chassis_Visual_Go((round > 1U) ? CHASSIS_VISUAL_STACKING_RING : CHASSIS_VISUAL_COLOR_RING,
                      400, 300, 180, 100U);
    Chassis_Lock();
    Main_PutGroundByOrder(order, (round > 1U));
}

static void Main_Execute(void)
{
#if DEBUG_USE_BLUETOOTH
    /* 蓝牙手柄调试模式：不自动跑全场，等待 OPS 就绪后锁底盘，全权交由 HC-04 手柄控制 */
    Chassis_Lock();
    Chassis_Odometry_WaitReady();
    Tower_Action_Do(TOWER_ACTION_RESET);
    return;
#else
    Chassis_Odometry_WaitReady();
    Tower_Action_Do(TOWER_ACTION_RESET);
    Tower_Action_Do(TOWER_ACTION_MOVE);

    HMI_SetRaceMode(true);
    HMI_Race_Reset();

    /* 出启停区 -> 扫码区获取 12 位任务码 */
    Chassis_Go_Pos_Near(-150, 150, 0);
    Chassis_Go_Pos(-100, 900, 0);
    Chassis_Lock();
    QR_WaitTaskCode(10000U);

    /* 拐角前往原料区 */
    Chassis_Go_Pos_Near(-150, 1900, 0);
    Chassis_Go_Pos_Near(-150, 1900, 90);

    /* 第 1 轮 & 第 2 轮 */
    Main_RunRound(1U);
    Main_RunRound(2U);

    /* 返回启停区 */
    Tower_Action_Start(TOWER_ACTION_MOVE);
    Chassis_Go_Pos_Near(-1900, 1065, 90);
    Chassis_Go_Pos_Near(-150, 1065, 90);
    Chassis_Go_Pos_Near(-150, 150, 0);
    Chassis_Go_Pos(0, 0, 0);
    Chassis_Lock();
    Tower_Action_Wait();
    Tower_Action_Do(TOWER_ACTION_RESET);

    HMI_SetRaceMode(false);
#endif
}

void Main_Task(void *argument)
{
    (void)argument;

    Main_Init();
    Main_Execute();

    for (;;)
    {
        osDelay(100U);
    }
}
