#include "Main_task.h"

#include "Chassis_control.h"
#include "Tower_task.h"
#include "Tower_control.h"
#include "Tower_action.h"
#include "visual_request.h"

#include "dvc_stepmotor.h"
#include "bsp_buzzer.h"
#include "bsp_ws2812.h"


/* =========================================================
 * 主任务初始化
 * ========================================================= */

void Main_Init(void)
{
    /* 启动提示音：上行三音琶音，表示系统就绪 */
    // Buzzer_Init();
    // Buzzer_StartupSound();
}


/* =========================================================
 * 主任务执行
 * ========================================================= */

static void Main_Execute(void)
{
    /* =====================================================
     * 1. 机构初始化与复位
     * ===================================================== */

    // Tower_Action_Start(TOWER_ACTION_RESET);
    // osDelay(2000);

    // Tower_Action_Start(TOWER_ACTION_MOVE);


    /* =====================================================
     * 2. 底盘单点运动测试
     * ===================================================== */

    // Chassis_Go_Pos(0, 2000, 0);
    // Chassis_Go_Pos(0, 0, 0);


    /* =====================================================
     * 3. 智能物流搬运路线测试
     * ===================================================== */

    /* ---------- 第一趟 ---------- */

   //出启动区
    Chassis_Go_Pos_Near(-150, 150, 0);

    // 扫码区
    // Chassis_Go_Pos_Near(-150, 1050, 0);

    // 拐角
    // Chassis_Go_Pos_Near(-150, 1900, 90);

    // 原料区
    // Chassis_Go_Pos_Near(-1100, 1900, 90);

    // 前往粗加工区掉头
    // Chassis_Go_Pos_Near(-1100, 1900, 0);

    // 到达粗加工区
    // Chassis_Go_Pos_Near(-1100, 200, 0);
    // Chassis_Go_Pos_Near(-1100, 200, -90);

    // 前往暂存区
    // Chassis_Go_Pos_Near(-1900, 200, -90);
    // Chassis_Go_Pos_Near(-1900, 200, 180);

    // 到达暂存区
    // Chassis_Go_Pos_Near(-1900, 1065, 180);


    /* ---------- 第二趟 ---------- */

    // 前往原料区
    // Chassis_Go_Pos_Near(-1900, 1900, 90);

    // 原料区
    // Chassis_Go_Pos_Near(-1099, 1900, 90);

    // 前往粗加工区掉头
    // Chassis_Go_Pos_Near(-1100, 1900, 0);
    // Chassis_Go_Pos_Near(-1100, 1000, 0);

    // 到达粗加工区
    // Chassis_Go_Pos_Near(-1100, 200, -90);

    // 前往暂存区
    // Chassis_Go_Pos_Near(-1900, 200, -90);
    // Chassis_Go_Pos_Near(-1900, 1065, 180);

    // 返回路线
    // Chassis_Go_Pos_Near(-1900, 1065, 90);
    // Chassis_Go_Pos_Near(-150, 1065, 90);

    // 出启动区
    // Chassis_Go_Pos_Near(-150, 150, 0);

    // 返回启动区
    // Chassis_Go_Pos_Near(0, 0, 0);


    /* =====================================================
     * 4. 底盘停车
     * ===================================================== */

    // osDelay(1000);
    // Chassis_Lock();


    /* =====================================================
     * 5. 塔吊机构动作测试
     * ===================================================== */

    /* ---------- 托盘抓取与放置 ---------- */

    // Tower_Grab_Tray(1);
    // Tower_Put_Ground(1);

    // Tower_Grab_Tray(2);
    // Tower_Put_Ground(2);

    // Tower_Grab_Tray(3);
    // Tower_Put_Ground(3);


    /* ---------- 地面抓取与车上放置 ---------- */

    // Tower_Grab_Ground(1);
    // Tower_Put_Car(1);

    // Tower_Grab_Ground(2);
    // Tower_Put_Car(2);

    // Tower_Grab_Ground(3);
    // Tower_Put_Car(3);
}


/* =========================================================
 * 主任务入口
 * ========================================================= */

void Main_Task(void *argument)
{
    (void)argument;

    Main_Init();

    /* 执行主任务动作 */
    Main_Execute();

    /* 主任务循环 */
    for (;;)
    {
        osDelay(100);
    }
}