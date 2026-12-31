#include "dvc_hc04.h"

#include "usart.h"
#include "Chassis_control.h"
#include "Chassis_Odometry.h"
#include "Tower_control.h"
#include "Tower_action.h"
#include "bsp_buzzer.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* ==================== 参数配置 ==================== */

#define HC04_UART               huart7
#define HC04_RX_RING_SIZE       128U
#define HC04_FRAME_MAX_LEN      32U
#define HC04_CMD_TIMEOUT_MS     450U    /* 遥控丢帧超时自动刹停 (ms) */
#define HC04_TX_PERIOD_MS       200U    /* 5 Hz 上报 @T 遥测帧，兼容 9600/115200 */
#define HC04_JOG_LIN_VEL        40
#define HC04_JOG_ROT_VEL        20
#define HC04_NAILONG_AXIS_MAP   1       /* 1 = 奶龙遥控(a=前,b=左); 0 = hc04网页(a=右,b=前) */

/* ==================== 内部状态 ==================== */

static uint8_t  s_rx_byte = 0U;
static uint8_t  s_ring[HC04_RX_RING_SIZE];
static volatile uint16_t s_ring_head = 0U;
static volatile uint16_t s_ring_tail = 0U;

static char     s_frame[HC04_FRAME_MAX_LEN];
static uint8_t  s_frame_len = 0U;
static bool     s_in_frame  = false;

static bool     s_armed = false;
static char     s_state = 'W';
static int8_t   s_vx = 0, s_vy = 0, s_vw = 0;
static uint32_t s_last_cmd_tick = 0U;
static uint32_t s_last_tx_tick  = 0U;
static uint8_t  s_tx_div = 0U;

/* 塔吊手动点动目标值 */
static int16_t  s_lift_pos   = 140;
static int16_t  s_tele_pos   = 5;
static int16_t  s_gimbal_deg = 0;

/* ==================== 辅助函数 ==================== */

static int HC04_HexVal(char ch)
{
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    return -1;
}

static bool HC04_ParseHexByte(const char *p, uint8_t *out)
{
    int hi = HC04_HexVal(p[0]);
    int lo = HC04_HexVal(p[1]);
    if (hi < 0 || lo < 0) return false;
    *out = (uint8_t)((hi << 4) | lo);
    return true;
}

static int8_t HC04_ClampI8(int val, int lim)
{
    if (val > lim)  return (int8_t)lim;
    if (val < -lim) return (int8_t)(-lim);
    return (int8_t)val;
}

static void HC04_StopChassis(void)
{
    s_vx = 0;
    s_vy = 0;
    s_vw = 0;
    Chassis_Lock();
}

static void HC04_ApplyVel(int8_t vx, int8_t vy, int8_t vw)
{
    if (!s_armed || !Chassis_Odometry_IsReady())
        return;

    s_vx = HC04_ClampI8(vx, 60);
    s_vy = HC04_ClampI8(vy, 60);
    s_vw = HC04_ClampI8(vw, 30);
    s_last_cmd_tick = HAL_GetTick();

    if (s_vx == 0 && s_vy == 0 && s_vw == 0)
    {
        Chassis_Lock();
        s_state = 'S';
    }
    else
    {
        Chassis_Control_SetVisualVel((float)s_vx, (float)s_vy, (float)s_vw);
        s_state = 'V';
    }
}

/* ==================== 指令分发 ==================== */

static void HC04_HandleAction(const char *act)
{
    if (strcmp(act, "GRAB") == 0)
    {
        Tower_Claw_off();
    }
    else if (strcmp(act, "DROP") == 0)
    {
        Tower_Claw_on();
    }
    else if (strcmp(act, "UP") == 0)
    {
        s_lift_pos = (s_lift_pos + 15 <= 140) ? (s_lift_pos + 15) : 140;
        Tower_SetLift_Pos(s_lift_pos, 2500, 220);
    }
    else if (strcmp(act, "DOWN") == 0)
    {
        s_lift_pos = (s_lift_pos - 15 >= 20) ? (s_lift_pos - 15) : 20;
        Tower_SetLift_Pos(s_lift_pos, 2500, 220);
    }
    else if (strcmp(act, "OUT") == 0 || strcmp(act, "EXT") == 0)
    {
        s_tele_pos = (s_tele_pos + 15 <= 130) ? (s_tele_pos + 15) : 130;
        Tower_SetTelescope_Pos(s_tele_pos, 2500, 20);
    }
    else if (strcmp(act, "IN") == 0 || strcmp(act, "RET") == 0)
    {
        s_tele_pos = (s_tele_pos - 15 >= 0) ? (s_tele_pos - 15) : 0;
        Tower_SetTelescope_Pos(s_tele_pos, 2500, 20);
    }
    else if (strcmp(act, "GIML") == 0 || strcmp(act, "LEFT") == 0)
    {
        s_gimbal_deg = (s_gimbal_deg + 15 <= 135) ? (s_gimbal_deg + 15) : 135;
        Tower_SetGimbal_Angle(s_gimbal_deg);
    }
    else if (strcmp(act, "GIMR") == 0 || strcmp(act, "RIGHT") == 0)
    {
        s_gimbal_deg = (s_gimbal_deg - 15 >= -135) ? (s_gimbal_deg - 15) : -135;
        Tower_SetGimbal_Angle(s_gimbal_deg);
    }
    else if (strcmp(act, "TRAY1") == 0)
    {
        Tower_Tray_SetSlot(1U);
    }
    else if (strcmp(act, "TRAY2") == 0)
    {
        Tower_Tray_SetSlot(2U);
    }
    else if (strcmp(act, "TRAY3") == 0)
    {
        Tower_Tray_SetSlot(3U);
    }
    else if (strcmp(act, "IDENT") == 0 || strcmp(act, "WAVE") == 0)
    {
        s_gimbal_deg = 0;
        s_lift_pos   = 130;
        s_tele_pos   = 120;
        Tower_Action_Start(TOWER_ACTION_IDENTIFY);
    }
    else if (strcmp(act, "MOVE") == 0 || strcmp(act, "CHEER") == 0)
    {
        s_gimbal_deg = -125;
        s_lift_pos   = 140;
        s_tele_pos   = 45;
        Tower_Action_Start(TOWER_ACTION_MOVE);
    }
    else if (strcmp(act, "HOME") == 0)
    {
        s_lift_pos   = 140;
        s_tele_pos   = 5;
        s_gimbal_deg = 0;
        Tower_Action_Start(TOWER_ACTION_RESET);
    }
    else if (strcmp(act, "BEEP") == 0)
    {
        Buzzer_Beep(1800U, 60U, 2U);
    }
}

static void HC04_HandleFrame(const char *f, uint8_t len)
{
    /* !AA# 解锁 */
    if (len == 4U && strcmp(f, "!AA#") == 0)
    {
        if (Chassis_Odometry_IsReady())
        {
            s_armed = true;
            s_state = 'S';
            HC04_StopChassis();
        }
        return;
    }

    /* !XX# 锁定急停 */
    if (len == 4U && strcmp(f, "!XX#") == 0)
    {
        s_armed = false;
        s_state = Chassis_Odometry_IsReady() ? 'X' : 'W';
        HC04_StopChassis();
        return;
    }

    /* !SS# 保持解锁并停车 */
    if (len == 4U && strcmp(f, "!SS#") == 0)
    {
        HC04_StopChassis();
        if (s_armed) s_state = 'S';
        return;
    }

    /* !V<aa><bb><cc><cs># 连续摇杆速度帧（protocol.js 协议） */
    if (len == 11U && f[0] == '!' && f[1] == 'V' && f[10] == '#')
    {
        uint8_t a, b, c, cs;
        if (HC04_ParseHexByte(&f[2], &a) &&
            HC04_ParseHexByte(&f[4], &b) &&
            HC04_ParseHexByte(&f[6], &c) &&
            HC04_ParseHexByte(&f[8], &cs))
        {
            uint8_t expect = (uint8_t)((90U + 3U * a + 5U * b + 7U * c) & 0xFFU);
            if (cs == expect)
            {
                int raw_a = (int)a - 128;
                int raw_b = (int)b - 128;
                int raw_c = (int)c - 128;
#if HC04_NAILONG_AXIS_MAP
                /* 奶龙遥控：a=前进(+), b=左移(+), c=逆时针(+)
                 * MC02 底盘：Vx=右移(+), Vy=前进(+), W=逆时针(+) */
                HC04_ApplyVel((int8_t)(-raw_b), (int8_t)(raw_a), (int8_t)(raw_c));
#else
                HC04_ApplyVel((int8_t)(raw_a), (int8_t)(raw_b), (int8_t)(raw_c));
#endif
            }
        }
        return;
    }

    /* 方向点动快捷指令（nailong-remote 兼容） */
    if (len == 4U)
    {
        if (strcmp(f, "!FF#") == 0) { HC04_ApplyVel(0,  HC04_JOG_LIN_VEL, 0); return; }
        if (strcmp(f, "!BB#") == 0) { HC04_ApplyVel(0, -HC04_JOG_LIN_VEL, 0); return; }
        if (strcmp(f, "!LL#") == 0) { HC04_ApplyVel(-HC04_JOG_LIN_VEL, 0, 0); return; }
        if (strcmp(f, "!RR#") == 0) { HC04_ApplyVel( HC04_JOG_LIN_VEL, 0, 0); return; }
        if (strcmp(f, "!QQ#") == 0) { HC04_ApplyVel(0, 0,  HC04_JOG_ROT_VEL); return; }
        if (strcmp(f, "!EE#") == 0) { HC04_ApplyVel(0, 0, -HC04_JOG_ROT_VEL); return; }
    }

    /* !ACT:<NAME># 塔吊动作指令 */
    if (len > 6U && strncmp(f, "!ACT:", 5U) == 0 && f[len - 1U] == '#')
    {
        char act[16];
        uint8_t alen = (uint8_t)(len - 6U);
        if (alen >= sizeof(act)) alen = (uint8_t)(sizeof(act) - 1U);
        memcpy(act, &f[5], alen);
        act[alen] = '\0';
        HC04_HandleAction(act);
    }
}

/* ==================== 遥测上报 ==================== */

/* 发送 RC2027-HC04 标准 24 字节 @T 遥测帧（驱动 App 状态栏/地图/波形） */
static void HC04_SendTelemetry(void)
{
    int16_t px  = (int16_t)lroundf(Chassis_Odometry_GetX());
    int16_t py  = (int16_t)lroundf(Chassis_Odometry_GetY());
    int16_t yaw = (int16_t)lroundf(Chassis_Odometry_GetYaw() * 10.0f);

    uint8_t d[9];
    d[0] = (uint8_t)((uint16_t)px >> 8);
    d[1] = (uint8_t)((uint16_t)px & 0xFFU);
    d[2] = (uint8_t)((uint16_t)py >> 8);
    d[3] = (uint8_t)((uint16_t)py & 0xFFU);
    d[4] = (uint8_t)((uint16_t)yaw >> 8);
    d[5] = (uint8_t)((uint16_t)yaw & 0xFFU);
    d[6] = (uint8_t)((int)s_vx + 128);
    d[7] = (uint8_t)((int)s_vy + 128);
    d[8] = (uint8_t)((int)s_vw + 128);

    uint8_t sum = (uint8_t)s_state;
    for (uint8_t i = 0U; i < 9U; i++) sum = (uint8_t)(sum + d[i]);

    char buf[32];
    int n = snprintf(buf, sizeof(buf),
                     "@T%c%02X%02X%02X%02X%02X%02X%02X%02X%02X%02X#",
                     s_state,
                     d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8], sum);
    if (n > 0)
        HAL_UART_Transmit(&HC04_UART, (uint8_t *)buf, (uint16_t)n, 60U);

    /* 每 3 帧附加一条塔吊状态行（逗号+换行格式，奶龙遥控自动入图并刷新状态栏） */
    if (++s_tx_div >= 3U)
    {
        s_tx_div = 0U;
        char tbuf[48];
        int tn = snprintf(tbuf, sizeof(tbuf),
                          "G:%.1f,L:%.1f,T:%.1f\n",
                          Tower_GetGimbal_Angle(),
                          Tower_GetLift_Mm(),
                          Tower_GetTelescope_Mm());
        if (tn > 0)
            HAL_UART_Transmit(&HC04_UART, (uint8_t *)tbuf, (uint16_t)tn, 60U);
    }
}

/* ==================== 对外接口 ==================== */

void HC04_Init(uint32_t baudrate)
{
    s_ring_head = 0U;
    s_ring_tail = 0U;
    s_frame_len = 0U;
    s_in_frame  = false;
    s_armed     = false;
    s_state     = 'W';
    s_vx = s_vy = s_vw = 0;

    HC04_UART.Init.BaudRate = baudrate;
    HAL_UART_Init(&HC04_UART);
    HAL_UARTEx_EnableFifoMode(&HC04_UART);
    HAL_NVIC_SetPriority(UART7_IRQn, 5, 0);
    HAL_UART_Receive_IT(&HC04_UART, &s_rx_byte, 1U);
}

void HC04_OnRxComplete(void)
{
    uint16_t next = (uint16_t)((s_ring_head + 1U) % HC04_RX_RING_SIZE);
    if (next != s_ring_tail)
    {
        s_ring[s_ring_head] = s_rx_byte;
        s_ring_head = next;
    }
    HAL_UART_Receive_IT(&HC04_UART, &s_rx_byte, 1U);
}

void HC04_OnUartError(void)
{
    HAL_UART_Receive_IT(&HC04_UART, &s_rx_byte, 1U);
}

void HC04_RxWatchdog(void)
{
    if (HC04_UART.RxState == HAL_UART_STATE_READY)
        HAL_UART_Receive_IT(&HC04_UART, &s_rx_byte, 1U);
}

void HC04_Poll(void)
{
    /* 1. 消费环形缓冲，按 !...# 拆帧 */
    while (s_ring_tail != s_ring_head)
    {
        char ch = (char)s_ring[s_ring_tail];
        s_ring_tail = (uint16_t)((s_ring_tail + 1U) % HC04_RX_RING_SIZE);

        if (ch == '!')
        {
            s_in_frame  = true;
            s_frame_len = 0U;
            s_frame[s_frame_len++] = ch;
        }
        else if (s_in_frame)
        {
            if (s_frame_len < (HC04_FRAME_MAX_LEN - 1U))
                s_frame[s_frame_len++] = ch;
            else
                s_in_frame = false;

            if (ch == '#')
            {
                s_frame[s_frame_len] = '\0';
                HC04_HandleFrame(s_frame, s_frame_len);
                s_in_frame  = false;
                s_frame_len = 0U;
            }
        }
    }

    /* 2. OPS 状态与遥控超时保护 */
    if (!Chassis_Odometry_IsReady())
    {
        if (s_armed || s_state != 'W')
        {
            s_armed = false;
            s_state = 'W';
            HC04_StopChassis();
        }
    }
    else
    {
        if (s_state == 'W')
            s_state = 'X';

        if (s_armed && (s_vx || s_vy || s_vw) &&
            ((HAL_GetTick() - s_last_cmd_tick) >= HC04_CMD_TIMEOUT_MS))
        {
            HC04_StopChassis();
            s_state = 'S';
        }
    }

    /* 3. 定时上报遥测 */
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - s_last_tx_tick) >= HC04_TX_PERIOD_MS)
    {
        s_last_tx_tick = now;
        HC04_SendTelemetry();
    }
}
