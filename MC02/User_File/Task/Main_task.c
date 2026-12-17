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

/* 按二维码第 round 轮（1 或 2）的颜色代码（QR_Task.color[base+i]，范围 1~6），
 * 依次从物料台抓取 3 个物料放入车上托盘 1~3 号位；
 * QR_Task.order[base+i]（范围 1~3）为对应目标放置位置顺序 */
static void Main_GrabTableByQR(uint8_t round, int lock_yaw)
{
    uint8_t base = (round > 1U) ? 3U : 0U;

    for (uint8_t i = 0U; i < 3U; i++)
    {
        uint8_t code = QR_Task.color[base + i];
        if (code < 1U || code > COLOR_NUM)
            continue;

        Tower_Action_Do(TOWER_ACTION_IDENTIFY);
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

static void Main_Execute(void)
{
    /* 联测码垛：色环对准(400,300,0°) -> 锁底盘 -> 从托盘 1~3 号位依次取料码垛到 1/2/3 号位 -> 复位 */
    const uint8_t test_pos[3] = {1U, 2U, 3U};

    Chassis_Odometry_WaitReady();
    Tower_Action_Do(TOWER_ACTION_IDENTIFY);
    Chassis_Visual_Go(CHASSIS_VISUAL_STACKING_RING, 400, 300, 0, 200U);

    Chassis_Lock();
    Main_PutGroundByOrder(test_pos, true);
    Tower_Action_Do(TOWER_ACTION_RESET);

    /* 联测：扫码获取 12 位任务码 -> 按第 1 轮物料颜色码(QR_Task.color[0..2]，1~6)从物料台依次抓 3 个放托盘 */
    // Chassis_Odometry_WaitReady();
    // Chassis_Lock();
    // HMI_SetRaceMode(true);
    // HMI_Race_Reset();
    // if (QR_WaitTaskCode(60000U))
    // {
    //     Main_GrabTableByQR(1U, (int)Chassis_Odometry_GetYaw());
    //     Tower_Action_Do(TOWER_ACTION_RESET);
    // }

    /* 连测：依次从物料台视觉抓取 3 个不同颜色物料，放入车上托盘 1~3 号槽位 */
    // const uint8_t test_colors[3] = {COLOR_RED, COLOR_BLUE, COLOR_GREEN};
    // Chassis_Odometry_WaitReady();
    // int lock_yaw = (int)Chassis_Odometry_GetYaw();
    // for (uint8_t i = 0U; i < 3U; i++)
    // {
    //     Tower_Action_Do(TOWER_ACTION_IDENTIFY);
    //     Chassis_Visual_SetBlockColor(test_colors[i]);
    //     Chassis_Visual_Go(CHASSIS_VISUAL_MATERIAL_BLOCK, 400, 300, lock_yaw, 200U);
    //     Chassis_Lock();
    //     Tower_Grab_Table_ToCar((uint8_t)(i + 1U));
    // }
    // Tower_Action_Do(TOWER_ACTION_RESET);

    /* 单测地面/转盘动作组 */
    // Tower_Grab_Ground(2);
    // Tower_Put_Car(1);
    // osDelay(1000U);
    // Tower_Grab_Tray(1);
    // Tower_Put_Ground(2);
    // Tower_Action_Do(TOWER_ACTION_RESET);

    /* 全部 3 个槽位连测（单槽位调准后取消注释） */
    // for (uint8_t i = 1U; i <= 3U; i++) { Tower_Grab_Ground(i); Tower_Put_Car(i); }
    // for (uint8_t i = 1U; i <= 3U; i++) { Tower_Grab_Tray(i);   Tower_Put_Ground(i); }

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
