#include "Chassis_task.h"
#include "Chassis_Control.h"
#include "Chassis_Odometry.h"
#include "Chassis_Visual.h"
#include "dvc_ops.h"

/**
 * @brief 底盘任务
 * @note 负责底盘控制、编码器采集和里程计的周期调度
 */
void Chassis_Task(void *argument)
{
    (void)argument;

    /* 视觉模块初始化：必须先于 Chassis_Control_Init，
     * 否则那里的 osDelay(500) 会让 Debug_Task 先调用 Chassis_Visual_Start，
     * 之后这里的 Init 又把它重置回 IDLE。 */
    Chassis_Visual_Init();

    /* 底盘控制初始化 */
    Chassis_Control_Init();
    /* 里程计初始化 */
    Chassis_Odometry_Init();

    /* 底盘位置复位 */
    Chassis_ResetPos();


    for (;;)
    {
        /* 轮询读取电机编码器 */
        Chassis_Control_PollEncoder();

        /* 更新里程计 */
        OPS_StartupUpdate();
        Chassis_Odometry_Update();

        /* 同步里程计位置到底盘结构体 */
        chassis.Px = Chassis_Odometry_GetX();
        chassis.Py = Chassis_Odometry_GetY();

        /* 更新视觉定位状态机 */
        Chassis_Visual_Update();

        /* 执行底盘控制 */
        Chassis_Control_Update();

        osDelay(10);
    }
}
