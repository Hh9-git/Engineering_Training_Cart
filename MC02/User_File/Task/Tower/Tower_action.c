#include "Tower_action.h"
#include "Tower_control.h"
#include "cmsis_os2.h"


/**
 * @brief 塔吊目标位置更新
 * @param yaw        云台目标角度, 相对于舵机设定中位（0°）
 * @param lift       升降目标位置，mm
 * @param telescope  伸缩目标位置，mm
 */
void Tower_Target_Update(int16_t yaw,
                         int16_t lift,
                         int16_t telescope)
{
    Tower_Control(yaw,
                  lift,
                  3000,
                  telescope,
                  3000);
}



void Tower_Claw_on(void)
{
    Tower_SetClaw_Angle(0);  // 打开
}

void Tower_Claw_off(void)
{
    Tower_SetClaw_Angle(90);  // 闭合
}


/* 当前动作和动作状态 */
static volatile Tower_Action_Type_t current_action = TOWER_ACTION_IDLE;

typedef enum
{
    ACTION_STEP_IDLE = 0,
    ACTION_STEP_MOVE,
    ACTION_STEP_FINISHED
} Tower_Action_Step_t;

static volatile Tower_Action_Step_t current_step = ACTION_STEP_IDLE;
static uint32_t action_start_tick = 0U;
static uint32_t action_duration_ms = 0U;

/* 初始化动作模块 */
void Tower_Action_Init(void)
{
    current_action = TOWER_ACTION_IDLE;
    current_step = ACTION_STEP_IDLE;
    action_start_tick = 0U;
    action_duration_ms = 0U;
}

/* 启动指定动作 */
void Tower_Action_Start(Tower_Action_Type_t action)
{
    if (current_step != ACTION_STEP_IDLE &&
        current_step != ACTION_STEP_FINISHED)
    {
        return;   // 当前动作未结束，不接受新动作
    }

    if (action == TOWER_ACTION_IDLE)
    {
        current_action = TOWER_ACTION_IDLE;
        current_step = ACTION_STEP_IDLE;
        return;
    }

    current_action = action;
    current_step = ACTION_STEP_IDLE;
}

/* 查询动作是否完成 */
uint8_t Tower_Action_IsFinished(void)
{
    return (current_step == ACTION_STEP_FINISHED);
}

/* 阻塞等待当前动作完成 */
void Tower_Action_Wait(void)
{
    while (current_action != TOWER_ACTION_IDLE &&
           current_step != ACTION_STEP_FINISHED)
    {
        osDelay(10);
    }
}

/* 启动并等待完成 */
void Tower_Action_Do(Tower_Action_Type_t action)
{
    Tower_Action_Start(action);
    Tower_Action_Wait();
}

/* 周期执行动作（非阻塞时间戳状态机，绝不阻塞 Tower_Motor_Run） */
void Tower_Action_Run(void)
{
    if (current_action == TOWER_ACTION_IDLE)
        return;

    if (current_step == ACTION_STEP_IDLE)
    {
        switch (current_action)
        {
            case TOWER_ACTION_RESET:
                /* 复位姿态 */
                Tower_Reset_Posture();
                action_duration_ms = 1000U;
                action_start_tick = HAL_GetTick();
                current_step = ACTION_STEP_MOVE;
                break;

            case TOWER_ACTION_MOVE:
                /* 行驶姿态 */
                Tower_Move_Posture();
                action_duration_ms = 1000U;
                action_start_tick = HAL_GetTick();
                current_step = ACTION_STEP_MOVE;
                break;

            case TOWER_ACTION_IDENTIFY:
                /* 识别姿态（从 -125° 回 0° 约 850ms，留足 1000ms） */
                Tower_Identify_Posture();
                action_duration_ms = 1000U;
                action_start_tick = HAL_GetTick();
                current_step = ACTION_STEP_MOVE;
                break;

            case TOWER_ACTION_GRAB_GROUND:
                /* 地面抓取姿态 */
                current_step = ACTION_STEP_FINISHED;
                break;

            case TOWER_ACTION_PUT_GROUND:
                /* 地面放置姿态：等待确定实际位置 */
                break;

            default:
                break;
        }
    }
    else if (current_step == ACTION_STEP_MOVE)
    {
        if ((HAL_GetTick() - action_start_tick) >= action_duration_ms)
        {
            current_step = ACTION_STEP_FINISHED;
        }
    }
}



/**
 * @brief 塔吊复位姿态
 * @note 夹爪打开，云台、升降和伸缩机构回到初始位置（非阻塞，只下发目标）
 */
void Tower_Reset_Posture(void)
{
    /* 夹爪打开 */
    Tower_Claw_on();

    /* 塔吊机构回到复位位置 */
    Tower_Target_Update(0, 140, 5);
}


/**
 * @brief 塔吊行驶姿态
 * @note 降低重心，收回伸缩机构，固定夹爪（非阻塞，只下发目标）
 */
void Tower_Move_Posture(void)
{
    /* 夹爪保持安全状态 */
    Tower_Claw_on();

    /* 塔吊机构调整至行驶位置 */
    Tower_Target_Update(-125, 140, 45);
}





/**
 * @brief 塔吊识别姿态
 * @note 云台回到中位，升降和伸缩机构移动到识别位置
 */
void Tower_Identify_Posture(void)
{
    /* 夹爪打开 */
    Tower_Claw_on();

    /* 塔吊机构移动到识别位置 */
    Tower_Target_Update(0, 130, 120);
}



/**
 * @brief 地面抓取物料
 * @param position 1左侧，2中间，3右侧
 */
void Tower_Grab_Ground(uint8_t position)
{
    int16_t yaw;
    int16_t telescope;

    switch (position)
    {
        case 1:  // 左侧：物料3
            yaw = 45;
            telescope = 60;
            break;

        case 2:  // 中间：物料2
            yaw = 0;
            telescope = 0;
            break;

        case 3:  // 右侧：物料1
            yaw = -45;
            telescope = 60;
            break;

        default:
            return;
    }

    /* 1. 打开夹爪 */
    Tower_Claw_on();
    osDelay(500);

    /* 2. 移动到物料上方
     *    云台 100°/s，最坏情况从 -125° 转到 +45°（170°）要 1.7s */
    Tower_Target_Update(yaw, 140, telescope);
    osDelay(1800);

    /* 3. 下降到抓取高度 */
    Tower_Target_Update(yaw, 35, telescope);
    osDelay(1500);

    /* 4. 闭合夹爪 */
    Tower_Claw_off();
    osDelay(1000);

    /* 5. 上升到转移高度（留足抬升时间，防止云台提前转向撞车架） */
    Tower_Target_Update(yaw, 140, telescope);
    osDelay(1000);


}




/**
 * @brief 将物料放置到地面
 * @param position 1左侧，2中间，3右侧
 */
void Tower_Put_Ground(uint8_t position)
{
    int16_t yaw;
    int16_t telescope;

    /* 1. 根据位置选择放置坐标 */
    switch (position)
    {
        case 1:  // 左侧
            yaw = 45;
            telescope = 100;
            break;

        case 2:  // 中间
            yaw = 0;
            telescope = 25;
            break;

        case 3:  // 右侧
            yaw = -42;
            telescope = 85;
            break;

        default:
            return;
    }

    /* 2. 移动到放置位置上方（云台 100°/s，满行程 2.7s） */
    Tower_Target_Update(yaw, 140, telescope);
    osDelay(1800);

    /* 3. 下降到放置高度 */
    Tower_Target_Update(yaw, 20, telescope);
    osDelay(1000);

    /* 4. 打开夹爪，释放物料 */
    Tower_Claw_on();
    osDelay(500);

    /* 5. 抬升到安全高度 */
    Tower_Target_Update(yaw, 140, telescope);
    osDelay(1000);
}

/* 第二轮码垛放置高度（按实车第一层物料高度微调） */
#define STACK_PUT_LIFT  75

/**
 * @brief 第二轮码垛：将物料放置到地面第一层物料正上方
 * @param position 1左侧，2中间，3右侧
 */
void Tower_Put_Stack(uint8_t position)
{
    int16_t yaw;
    int16_t telescope;

    switch (position)
    {
        case 1:  // 左侧
            yaw = 45;
            telescope = 100;
            break;

        case 2:  // 中间
            yaw = 0;
            telescope = 25;
            break;

        case 3:  // 右侧
            yaw = -42;
            telescope = 80;
            break;

        default:
            return;
    }

    /* 1. 移动到目标正上方安全高度 */
    Tower_Target_Update(yaw, 140, telescope);
    osDelay(1800);

    /* 2. 下降到码垛高度 */
    Tower_Target_Update(yaw, STACK_PUT_LIFT, telescope);
    osDelay(800);

    /* 3. 打开夹爪，轻放物料 */
    Tower_Claw_on();
    osDelay(500);

    /* 4. 抬升回安全高度 */
    Tower_Target_Update(yaw, 140, telescope);
    osDelay(800);
}

/**
 * @brief 将物料放置到车上托盘
 * @param order 1、2、3号放置位置
 */
void Tower_Put_Car(uint8_t order)
{
    if (order < 1 || order > 3)
        return;

    switch (order)
    {
        case 1:
            Tower_SetTray_Angle(135);
            break;
        case 2: 
            Tower_SetTray_Angle(0);
            break;
        case 3:
            Tower_SetTray_Angle(-110);
            break;
        default:
            break;
    }    
    osDelay(1000);


    /* 2. 移到托盘正上方（云台从上一位置转到 -125° 最多 170°） */
    Tower_Target_Update(-125, 140, 40);
    osDelay(1800);

    /* 3. 下降到托盘放置高度 */
    Tower_Target_Update(-125, 115, 40);
    osDelay(600);

    /* 4. 打开夹爪，释放物料 */
    Tower_Claw_on();
    osDelay(500);

    /* 5. 抬升回安全高度，避免云台转走时碰倒物料 */
    Tower_Target_Update(-125, 140, 40);
    osDelay(600);

}


/**
 * @brief 从车上托盘抓取物料
 * @param order 1、2、3号抓取位置
 */
void Tower_Grab_Tray(uint8_t order)
{
    if (order < 1 || order > 3)
        return;
    
        /* 2. 打开夹爪 */
    Tower_Claw_on();
    osDelay(100);

        osDelay(1000);
    /* 3. 移动到转盘物料抓取位置 */
    Tower_Target_Update(-125, 140, 40);  // 暂定位置
    //  /* 5. 抬升到安全高度 */
    // Tower_Target_Update(-125, 140, 60);
    osDelay(1000);

   
    /* 1. 转盘转到对应物料位置 */
    switch (order)
    {
        case 1:
            Tower_SetTray_Angle(135);
            break;

        case 2:
            Tower_SetTray_Angle(0);
            break;

        case 3:
            Tower_SetTray_Angle(-110);
            break;

        default:
            return;
    }

    osDelay(1000);


      /* 3. 移动到转盘物料抓取位置 */
    Tower_Target_Update(-125, 110, 40);  // 暂定位置
    osDelay(800);

    /* 4. 闭合夹爪，抓取物料 */
    Tower_Claw_off();
    osDelay(1000);

    /* 5. 抬升到安全高度 */
    Tower_Target_Update(-125, 140, 50);
    osDelay(1000);
}


/* 原料区物料台抓取参数（按实车高度与伸出长度微调） */
#define TABLE_GRAB_YAW         0
#define TABLE_GRAB_TELESCOPE   30
#define TABLE_GRAB_LIFT        95
#define TABLE_SAFE_LIFT        140

/**
 * @brief 从原料区物料台抓取物料
 */
void Tower_Grab_Table(void)
{
    /* 1. 打开夹爪并移到物料台正上方 */
    Tower_Claw_on();
    Tower_Target_Update(TABLE_GRAB_YAW, TABLE_SAFE_LIFT, TABLE_GRAB_TELESCOPE);
    osDelay(1000);

    /* 2. 下降到物料台抓取高度 */
    Tower_Target_Update(TABLE_GRAB_YAW, TABLE_GRAB_LIFT, TABLE_GRAB_TELESCOPE);
    osDelay(800);

    /* 3. 闭合夹爪夹紧物料 */
    Tower_Claw_off();
    osDelay(600);

    /* 4. 抬升到安全转移高度 */
    Tower_Target_Update(TABLE_GRAB_YAW, TABLE_SAFE_LIFT, TABLE_GRAB_TELESCOPE);
    osDelay(800);
}

/**
 * @brief 从物料台抓取物料并放入车上转盘指定槽位 (1~3)
 */
void Tower_Grab_Table_ToCar(uint8_t order)
{
    Tower_Grab_Table();
    Tower_Put_Car(order);
}

//摄像头画面中的目标中心点（320, 230）对应的坐标
#define center_x 320
#define center_y 230


