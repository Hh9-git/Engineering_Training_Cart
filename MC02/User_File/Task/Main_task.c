#include "Main_task.h"

#include "Chassis_control.h"
#include "Chassis_Odometry.h"
#include "Chassis_visual.h"
#include "Tower_action.h"
#include "QR.h"
#include "visual_unpack.h"
#include "hmi_console.h"
#include "bsp_buzzer.h"

void Main_Init(void)
{
    Buzzer_Init();
}

static void Main_RunRound(uint8_t round)
{
    if (round > 1U)
    {
        Chassis_Go_Pos_Near(-1900, 1900, 180);
        Chassis_Go_Pos_Near(-1900, 1900, 90);
    }

    /* 原料区 */
    // Tower_Action_Start(TOWER_ACTION_IDENTIFY);
    Chassis_Go_Pos(-1050, 1900, 90);
    // Tower_Action_Wait();
    // Chassis_Visual_CalibAndSync(CHASSIS_VISUAL_MATERIAL_TRAY, 400, 300, 90, -1050, 1900, 90);

    /* 粗加工区 */
    // Tower_Action_Start(TOWER_ACTION_MOVE);
    Chassis_Go_Pos_Near(-1050, 1900, 0);
    Chassis_Go_Pos_Near(-1050, 200, 0);
    // Tower_Action_Start(TOWER_ACTION_IDENTIFY);
    Chassis_Go_Pos(-1050, 200, -90);
    // Tower_Action_Wait();
    // Chassis_Visual_CalibAndSync(CHASSIS_VISUAL_COLOR_RING, 400, 300, -90, -1050, 200, -90);

    /* 暂存区 */
    // Tower_Action_Start(TOWER_ACTION_MOVE);
    Chassis_Go_Pos_Near(-1900, 200, -90);
    Chassis_Go_Pos_Near(-1900, 200, 180);
    // Tower_Action_Start(TOWER_ACTION_IDENTIFY);
    Chassis_Go_Pos(-1900, 1065, 180);
    // Tower_Action_Wait();
    // Chassis_Visual_CalibAndSync(CHASSIS_VISUAL_COLOR_RING, 400, 300, 180, -1900, 1065, 180);
}

static void Main_Execute(void)
{
    /* 单测黄色物料视觉闭环微调：等 OPS 就绪后请求黄色物料 (COLOR_YELLOW=1) 对准 (400, 300, 0°) */
    Chassis_Odometry_WaitReady();
    Chassis_Visual_SetBlockColor(COLOR_YELLOW);
    Chassis_Visual_Go(CHASSIS_VISUAL_MATERIAL_BLOCK, 400, 300, 0, 0U);

    /* ---------- 跑图主流程（联调完扫码后取消注释） ---------- */
    // Chassis_Odometry_WaitReady();
    // Tower_Action_Do(TOWER_ACTION_RESET);
    // Tower_Action_Do(TOWER_ACTION_MOVE);
    //
    // HMI_SetRaceMode(true);
    // HMI_Race_Reset();
    //
    // Chassis_Go_Pos_Near(-150, 150, 0);
    // Chassis_Go_Pos(-150, 1050, 0);
    // QR_WaitTaskCode(5000U);
    // Chassis_Go_Pos_Near(-150, 1900, 0);
    // Chassis_Go_Pos_Near(-150, 1900, 90);
    //
    // Main_RunRound(1U);
    // Main_RunRound(2U);
    //
    // Chassis_Go_Pos_Near(-1900, 1065, 90);
    // Chassis_Go_Pos_Near(-150, 1065, 90);
    // Chassis_Go_Pos_Near(-150, 150, 0);
    // Chassis_Go_Pos(0, 0, 0);
    // Chassis_Lock();
    //
    // HMI_SetRaceMode(false);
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
