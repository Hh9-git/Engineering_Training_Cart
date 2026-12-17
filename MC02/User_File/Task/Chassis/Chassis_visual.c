#include "Chassis_Visual.h"
#include "Chassis_Odometry.h"
#include "Chassis_Control.h"
#include "visual_unpack.h"
#include "visual_request.h"
#include "bsp_buzzer.h"
#include "cmsis_os2.h"
#include <math.h>

/* ==================== 参数配置 ==================== */

#define CHASSIS_VISUAL_RETRY_PERIOD    500U   /* 等首帧期间重发请求的间隔 (ms) */
#define CHASSIS_VISUAL_TOL_XY_FINE     3.0f   /* 精校准 XY 像素容限 */
#define CHASSIS_VISUAL_TOL_XY_COARSE   8.0f   /* 粗校准 XY 像素容限 */
#define CHASSIS_VISUAL_TOL_Z           0.8f   /* 航向容限 (deg) */
#define CHASSIS_VISUAL_STABLE_COUNT    10U    /* 连续稳定拍数 */
#define CHASSIS_VISUAL_LOST_TIMEOUT    300U   /* 丢帧超过 300 ms 立刻刹停，不拿旧坐标瞎冲 */
#define CHASSIS_VISUAL_ADJUST_TIMEOUT  8000U  /* 微调总超时 (ms) */

/* 像素误差 -> 车体速度方向符号 */
#define CHASSIS_VISUAL_SIGN_VX         (-1.0f)
#define CHASSIS_VISUAL_SIGN_VY         (-1.0f)

/* ==================== 内部状态 ==================== */

static volatile Chassis_Visual_State_e visual_state = CHASSIS_VISUAL_IDLE;
static uint8_t  visual_target      = 0U;
static uint8_t  visual_block_color = (uint8_t)COLOR_YELLOW;
static int      visual_target_x    = 0;
static int      visual_target_y    = 0;
static int      visual_target_z    = 0;
static uint32_t visual_start_tick  = 0U;
static uint32_t visual_adjust_tick = 0U;
static uint32_t visual_last_rx_tick = 0U;
static uint8_t  visual_stable_cnt  = 0U;
static volatile uint32_t visual_request_seq = 0U;
static uint32_t visual_last_seq    = 0U;

/* 便于调试观察最近一次视觉误差 */
static float visual_devx = 0.0f;
static float visual_devy = 0.0f;
static float visual_devz = 0.0f;

/* ==================== 内部辅助 ==================== */

static float Visual_Clamp(float v, float lim)
{
    if (v > lim)  return lim;
    if (v < -lim) return -lim;
    return v;
}

static uint32_t Visual_GetSeq(uint8_t target)
{
    if (target == CHASSIS_VISUAL_MATERIAL_TRAY)  return visual_tray_seq;
    if (target == CHASSIS_VISUAL_MATERIAL_BLOCK) return visual_block_seq;
    return visual_ring_seq;
}

static void Visual_SendRequest(uint8_t target)
{
    switch (target)
    {
        case CHASSIS_VISUAL_MATERIAL_TRAY:  Visual_Request_MaterialTray();            break;
        case CHASSIS_VISUAL_COLOR_RING:
        case CHASSIS_VISUAL_RING_CALIB:     Visual_Request_ColorRing();               break;
        case CHASSIS_VISUAL_STACKING_RING:  Visual_Request_StackingRing();            break;
        case CHASSIS_VISUAL_MATERIAL_BLOCK: Visual_Request_Material(visual_block_color); break;
        default: break;
    }
}

static void Visual_Finish(Chassis_Visual_State_e state)
{
    Chassis_Lock();
    Visual_Request_Idle();
    visual_state = state;
}

static void Visual_CalcError(float *devx, float *devy, float *devz)
{
    int16_t rx_x, rx_y;
    if (visual_target == CHASSIS_VISUAL_MATERIAL_TRAY)
    {
        rx_x = VIS_RX.tray_center_x;
        rx_y = VIS_RX.tray_center_y;
    }
    else if (visual_target == CHASSIS_VISUAL_MATERIAL_BLOCK)
    {
        rx_x = VIS_RX.block_x[visual_block_color];
        rx_y = VIS_RX.block_y[visual_block_color];
    }
    else
    {
        rx_x = VIS_RX.rgb_circle_x;
        rx_y = VIS_RX.rgb_circle_y;
    }

    *devy = CHASSIS_VISUAL_SIGN_VY * ((float)rx_x - (float)visual_target_x);
    *devx = CHASSIS_VISUAL_SIGN_VX * ((float)rx_y - (float)visual_target_y);

    float dz = (float)visual_target_z - Chassis_Odometry_GetYaw();
    if (dz > 180.0f)  dz -= 360.0f;
    if (dz < -180.0f) dz += 360.0f;
    *devz = dz;
}

/* ==================== 对外接口 ==================== */

void Chassis_Visual_Init(void)
{
    visual_state = CHASSIS_VISUAL_IDLE;
    visual_target = 0U;
    visual_stable_cnt = 0U;
}

void Chassis_Visual_SetBlockColor(uint8_t color)
{
    if (color < COLOR_NUM)
        visual_block_color = color;
}

void Chassis_Visual_Start(uint8_t target, int x, int y, int z, uint16_t delay)
{
    (void)delay;
    if (visual_state == CHASSIS_VISUAL_WAIT_DATA || visual_state == CHASSIS_VISUAL_ADJUSTING)
        return;

    if (target < CHASSIS_VISUAL_MATERIAL_TRAY || target > CHASSIS_VISUAL_MATERIAL_BLOCK)
    {
        visual_state = CHASSIS_VISUAL_ERROR;
        return;
    }

    visual_target      = target;
    visual_request_seq = Visual_GetSeq(target);
    visual_target_x    = x;
    visual_target_y    = y;
    visual_target_z    = z;
    visual_start_tick  = HAL_GetTick();
    visual_adjust_tick = 0U;
    visual_stable_cnt  = 0U;

    Chassis_Lock();
    Visual_Request_Idle();
    Visual_SendRequest(target);
    visual_state = CHASSIS_VISUAL_WAIT_DATA;
}

void Chassis_Visual_Stop(void)
{
    Visual_Finish(CHASSIS_VISUAL_IDLE);
    visual_target = 0U;
    visual_stable_cnt = 0U;
}

Chassis_Visual_State_e Chassis_Visual_GetState(void)
{
    return visual_state;
}

bool Chassis_Visual_Go(uint8_t target, int x, int y, int z, uint16_t delay)
{
    Chassis_Visual_Start(target, x, y, z, delay);
    while (visual_state == CHASSIS_VISUAL_WAIT_DATA || visual_state == CHASSIS_VISUAL_ADJUSTING)
        osDelay(10U);

    if (visual_state == CHASSIS_VISUAL_FINISHED)
    {
        Buzzer_Beep(2400U, 50U, 2U);
        if (delay > 0U)
            osDelay(delay);
        return true;
    }
    return false;
}

bool Chassis_Visual_CalibAndSync(uint8_t target, int px_x, int px_y, int px_z,
                                 float real_x, float real_y, float real_yaw)
{
    if (Chassis_Visual_Go(target, px_x, px_y, px_z, 100U))
    {
        Chassis_Odometry_SetPose(real_x, real_y, real_yaw);
        return true;
    }
    return false;
}

/* ==================== 周期更新 ==================== */

void Chassis_Visual_Update(void)
{
    if (visual_state == CHASSIS_VISUAL_WAIT_DATA)
    {
        uint32_t seq = Visual_GetSeq(visual_target);
        if (seq != visual_request_seq)
        {
            uint32_t now       = HAL_GetTick();
            visual_adjust_tick = now;
            visual_last_rx_tick = now;
            visual_last_seq    = seq;
            visual_stable_cnt  = 0U;
            visual_state       = CHASSIS_VISUAL_ADJUSTING;
            return;
        }

        /* 持续每 500 ms 重发请求，直到收到有效视觉帧，不再超时报错退出 */
        if ((HAL_GetTick() - visual_start_tick) >= CHASSIS_VISUAL_RETRY_PERIOD)
        {
            visual_start_tick = HAL_GetTick();
            Visual_SendRequest(visual_target);
        }
    }
    else if (visual_state == CHASSIS_VISUAL_ADJUSTING)
    {
        uint32_t now = HAL_GetTick();
        uint32_t seq = Visual_GetSeq(visual_target);
        if (seq != visual_last_seq)
        {
            visual_last_seq     = seq;
            visual_last_rx_tick = now;
        }

        /* 丢帧/目标移出视野超过 300 ms：立刻刹停，不拿旧坐标继续走 */
        if ((now - visual_last_rx_tick) >= CHASSIS_VISUAL_LOST_TIMEOUT)
        {
            visual_stable_cnt = 0U;
            Chassis_Control_SetVisualVel(0.0f, 0.0f, 0.0f);
            if ((now - visual_adjust_tick) >= CHASSIS_VISUAL_ADJUST_TIMEOUT)
                Visual_Finish(CHASSIS_VISUAL_ERROR);
            return;
        }
        float tol_xy = (visual_target == CHASSIS_VISUAL_RING_CALIB)
                       ? CHASSIS_VISUAL_TOL_XY_COARSE
                       : CHASSIS_VISUAL_TOL_XY_FINE;

        Visual_CalcError(&visual_devx, &visual_devy, &visual_devz);

        if (fabsf(visual_devx) <= tol_xy &&
            fabsf(visual_devy) <= tol_xy &&
            fabsf(visual_devz) <= CHASSIS_VISUAL_TOL_Z)
        {
            Chassis_Control_SetVisualVel(0.0f, 0.0f, 0.0f);
            if (++visual_stable_cnt >= CHASSIS_VISUAL_STABLE_COUNT)
                Visual_Finish(CHASSIS_VISUAL_FINISHED);
            return;
        }

        visual_stable_cnt = 0U;
        if ((HAL_GetTick() - visual_adjust_tick) >= CHASSIS_VISUAL_ADJUST_TIMEOUT)
        {
            Visual_Finish(CHASSIS_VISUAL_ERROR);
            return;
        }

        Chassis_Control_SetVisualVel(Visual_Clamp(0.3f * visual_devx, 25.0f),
                                     Visual_Clamp(0.3f * visual_devy, 25.0f),
                                     Visual_Clamp(1.8f * visual_devz, 18.0f));
    }
}
