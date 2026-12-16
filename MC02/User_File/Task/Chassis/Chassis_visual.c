#include "Chassis_Visual.h"
#include "Chassis_Odometry.h"
#include "Chassis_Control.h"
#include "visual_unpack.h"
#include "visual_request.h"
#include "bsp_buzzer.h"
#include "cmsis_os2.h"
#include <math.h>

/* ======================== 参数配置 ======================== */

/* 视觉数据等待超时，单位 ms */
#define CHASSIS_VISUAL_DATA_TIMEOUT    3000U

/* 超时后重发请求的次数上限（视觉板可能比主控上电慢，首帧请求会丢） */
#define CHASSIS_VISUAL_RETRY_MAX       5U

/* 视觉微调到位判定参数 */
#define CHASSIS_VISUAL_TOL_XY_FINE     3.0f   /* 精校准 XY 像素容限 */
#define CHASSIS_VISUAL_TOL_XY_COARSE   8.0f   /* 粗校准(RING_CALIB) XY 像素容限 */
#define CHASSIS_VISUAL_TOL_Z           2.0f   /* 角度容限 (deg) */
#define CHASSIS_VISUAL_STABLE_COUNT    10U    /* 连续稳定拍数（约 140 ms） */
#define CHASSIS_VISUAL_ADJUST_TIMEOUT  8000U  /* 微调总超时，防卡死 (ms) */

/* 像素误差 -> 车体系速度方向符号（实测若某轴远离目标，把对应符号改成 -1.0f） */
#define CHASSIS_VISUAL_SIGN_VX         (1.0f)
#define CHASSIS_VISUAL_SIGN_VY         (1.0f)

/* ======================== 模块内部变量 ======================== */

static volatile Chassis_Visual_State_e visual_state = CHASSIS_VISUAL_IDLE;

static uint8_t visual_target = 0U;

static int visual_target_x = 0;
static int visual_target_y = 0;
static int visual_target_z = 0;

static uint16_t visual_delay = 0U;

static uint32_t visual_start_tick = 0U;
static uint32_t visual_adjust_tick = 0U;

/* 已重发次数与连续到位计数 */
static uint8_t visual_retry = 0U;
static uint8_t visual_stable_cnt = 0U;

/* 最近一次视觉误差，模块级便于随时观察（局部变量只有停在 ADJUSTING 分支里才看得到） */
static float visual_devx = 0.0f;
static float visual_devy = 0.0f;
static float visual_devz = 0.0f;

static volatile uint32_t visual_request_seq = 0U;

/* ======================== 内部函数声明 ======================== */

static void Chassis_Visual_SendRequest(uint8_t target);
static void Chassis_Visual_CalculateVel(float devx, float devy, float devz,
                                        float *vx, float *vy, float *w);
/* ======================== 初始化 ======================== */

void Chassis_Visual_Init(void)
{
    visual_state = CHASSIS_VISUAL_IDLE;

    visual_target = 0U;

    visual_target_x = 0;
    visual_target_y = 0;
    visual_target_z = 0;

    visual_delay = 0U;

    visual_start_tick = 0U;
    visual_adjust_tick = 0U;

    visual_retry = 0U;
    visual_stable_cnt = 0U;
}

/* ======================== 发送视觉请求 ======================== */

static void Chassis_Visual_SendRequest(uint8_t target)
{
    switch (target)
    {
        case CHASSIS_VISUAL_MATERIAL_TRAY:
            Visual_Request_MaterialTray();
            break;

        case CHASSIS_VISUAL_COLOR_RING:
            Visual_Request_ColorRing();
            break;

        case CHASSIS_VISUAL_STACKING_RING:
            /*
             * 暂不处理。
             * 需要确认新协议中码垛色环对应的请求命令。
             */
            break;

        case CHASSIS_VISUAL_RING_CALIB:
            Visual_Request_ColorRing();
            break;

        default:
            break;
    }
}

/* ======================== 启动视觉定位 ======================== */

void Chassis_Visual_Start(uint8_t target,
                          int x,
                          int y,
                          int z,
                          uint16_t delay)
{
    if (visual_state == CHASSIS_VISUAL_WAIT_DATA ||
        visual_state == CHASSIS_VISUAL_ADJUSTING)
    {
        return;
    }

    if (target < CHASSIS_VISUAL_MATERIAL_TRAY ||
        target > CHASSIS_VISUAL_RING_CALIB)
    {
        visual_state = CHASSIS_VISUAL_ERROR;
        return;
    }

    visual_target = target;
/* 记录请求前的数据序号，避免使用旧数据 */
if (visual_target == CHASSIS_VISUAL_MATERIAL_TRAY)
{
    visual_request_seq = visual_tray_seq;
}
else
{
    visual_request_seq = visual_ring_seq;
}
    visual_target_x = x;
    visual_target_y = y;
    visual_target_z = z;

    visual_delay = delay;

    /* 清除旧定位状态 */
    Chassis_Lock();

    Visual_Request_Idle();

    /* 记录启动时间 */
    visual_start_tick = HAL_GetTick();
    visual_adjust_tick = 0U;

    visual_retry = 0U;
    visual_stable_cnt = 0U;

    /* 发送视觉识别请求 */
    Chassis_Visual_SendRequest(visual_target);

    visual_state = CHASSIS_VISUAL_WAIT_DATA;
}

/* ======================== 停止视觉定位 ======================== */

void Chassis_Visual_Stop(void)
{
    Chassis_Lock();

    Visual_Request_Idle();

    visual_state = CHASSIS_VISUAL_IDLE;

    visual_target = 0U;

    visual_delay = 0U;

    visual_retry = 0U;
    visual_stable_cnt = 0U;
}

/* ======================== 阻塞式视觉定位 ======================== */

bool Chassis_Visual_Go(uint8_t target,
                       int x,
                       int y,
                       int z,
                       uint16_t delay)
{
    Chassis_Visual_Start(target, x, y, z, delay);

    while (visual_state == CHASSIS_VISUAL_WAIT_DATA ||
           visual_state == CHASSIS_VISUAL_ADJUSTING)
    {
        osDelay(10U);
    }

    if (visual_state == CHASSIS_VISUAL_FINISHED)
    {
        Buzzer_Beep(2400U, 50U, 2U);  /* 视觉对准到位提示音 */
        if (delay > 0U)
        {
            osDelay(delay);
        }
        return true;
    }

    return false;
}

bool Chassis_Visual_CalibAndSync(uint8_t target,
                                 int px_x,
                                 int px_y,
                                 int px_z,
                                 float real_x,
                                 float real_y,
                                 float real_yaw)
{
    if (Chassis_Visual_Go(target, px_x, px_y, px_z, 100U))
    {
        Chassis_Odometry_SetPose(real_x, real_y, real_yaw);
        return true;
    }
    return false;
}

/* ======================== 获取定位状态 ======================== */

Chassis_Visual_State_e Chassis_Visual_GetState(void)
{
    return visual_state;
}




static void Chassis_Visual_CalculateError(
    float *devx,
    float *devy,
    float *devz)
{
    if (visual_target == CHASSIS_VISUAL_MATERIAL_TRAY)
    {
        *devy = CHASSIS_VISUAL_SIGN_VY * ((float)VIS_RX.tray_center_x - (float)visual_target_x);
        *devx = CHASSIS_VISUAL_SIGN_VX * ((float)VIS_RX.tray_center_y - (float)visual_target_y);
    }
    else
    {
        *devy = CHASSIS_VISUAL_SIGN_VY * ((float)VIS_RX.rgb_circle_x - (float)visual_target_x);
        *devx = CHASSIS_VISUAL_SIGN_VX * ((float)VIS_RX.rgb_circle_y - (float)visual_target_y);
    }

    /* 物料盘(0x02)与色环(0x05)协议均只传 XY，不传角度，统一用 OPS 锁航向 */
    float yaw = Chassis_Odometry_GetYaw();
    *devz = (float)visual_target_z - yaw;

    /* 角度误差限制到 -180°~180° */
    if (*devz > 180.0f)  *devz -= 360.0f;
    if (*devz < -180.0f) *devz += 360.0f;
}
static void Chassis_Visual_CalculateVel(float devx, float devy, float devz,
                                        float *vx, float *vy, float *w)
{
    *vx = 0.6f * devx;
    *vy = 0.6f * devy;
    *w  = 1.5f * devz;

    /* 速度限幅 */
    if (*vx > 45.0f)  *vx = 45.0f;
    if (*vx < -45.0f) *vx = -45.0f;

    if (*vy > 45.0f)  *vy = 45.0f;
    if (*vy < -45.0f) *vy = -45.0f;

    if (*w > 20.0f)  *w = 20.0f;
    if (*w < -20.0f) *w = -20.0f;
}





/* ======================== 视觉定位周期更新 ======================== */

void Chassis_Visual_Update(void)
{
    switch (visual_state)
    {
        case CHASSIS_VISUAL_IDLE:
        case CHASSIS_VISUAL_FINISHED:
        case CHASSIS_VISUAL_ERROR:
            break;

        case CHASSIS_VISUAL_WAIT_DATA:

    /* 判断是否收到本次请求的新数据 */
    if (visual_target == CHASSIS_VISUAL_MATERIAL_TRAY)
    {
        if (visual_tray_seq != visual_request_seq)
        {
            visual_adjust_tick = HAL_GetTick();
            visual_stable_cnt  = 0U;
            visual_state = CHASSIS_VISUAL_ADJUSTING;
            break;
        }
    }
    else if (visual_ring_seq != visual_request_seq)
    {
        visual_adjust_tick = HAL_GetTick();
        visual_stable_cnt  = 0U;
        visual_state = CHASSIS_VISUAL_ADJUSTING;
        break;
    }

    /* 等待超时：先重发请求，重发次数用完后才报错
     * （视觉板可能比主控上电慢，首帧请求会丢） */
    if ((HAL_GetTick() - visual_start_tick) >
        CHASSIS_VISUAL_DATA_TIMEOUT)
    {
        if (visual_retry < CHASSIS_VISUAL_RETRY_MAX)
        {
            visual_retry++;
            visual_start_tick = HAL_GetTick();
            Chassis_Visual_SendRequest(visual_target);
        }
        else
        {
            Chassis_Visual_Stop();
            visual_state = CHASSIS_VISUAL_ERROR;
        }
    }

    break;
        case CHASSIS_VISUAL_ADJUSTING:
        {
            float vx, vy, w;
            float tol_xy = (visual_target == CHASSIS_VISUAL_RING_CALIB)
                           ? CHASSIS_VISUAL_TOL_XY_COARSE
                           : CHASSIS_VISUAL_TOL_XY_FINE;

            Chassis_Visual_CalculateError(&visual_devx,
                                          &visual_devy,
                                          &visual_devz);

            /* 连续稳定到位判定 */
            if (fabsf(visual_devx) <= tol_xy &&
                fabsf(visual_devy) <= tol_xy &&
                fabsf(visual_devz) <= CHASSIS_VISUAL_TOL_Z)
            {
                Chassis_Control_SetVisualVel(0.0f, 0.0f, 0.0f);
                if (visual_stable_cnt < CHASSIS_VISUAL_STABLE_COUNT)
                {
                    visual_stable_cnt++;
                }
                if (visual_stable_cnt >= CHASSIS_VISUAL_STABLE_COUNT)
                {
                    Chassis_Lock();
                    Visual_Request_Idle();
                    visual_state = CHASSIS_VISUAL_FINISHED;
                }
                break;
            }

            visual_stable_cnt = 0U;

            /* 微调总超时保护，避免异常时永久卡死 */
            if ((HAL_GetTick() - visual_adjust_tick) >= CHASSIS_VISUAL_ADJUST_TIMEOUT)
            {
                Chassis_Lock();
                Visual_Request_Idle();
                visual_state = CHASSIS_VISUAL_ERROR;
                break;
            }

            Chassis_Visual_CalculateVel(visual_devx,
                                        visual_devy,
                                        visual_devz,
                                        &vx, &vy, &w);

            Chassis_Control_SetVisualVel(vx, vy, w);

            break;
        }
        default:
            Chassis_Visual_Stop();
            visual_state = CHASSIS_VISUAL_ERROR;
            break;
    }
}



